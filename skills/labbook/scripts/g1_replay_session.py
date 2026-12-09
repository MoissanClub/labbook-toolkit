"""Operator-facing phases for the reviewed G1 arm SDK."""

from contextlib import contextmanager
import json
import math
import os
import select
import shutil
import signal
import subprocess
import sys
import termios
import time
import tty


class CompleteReplay(Exception):
    """End this run with the stock-controller release path."""


class EmergencyStop(Exception):
    """Abort this sequence and request the reviewed robot damping action."""


@contextmanager
def keyboard():
    fd = sys.stdin.fileno()
    if not os.isatty(fd):
        raise ValueError("Hardware replay requires an interactive terminal for P, S, and Ctrl-C.")
    previous = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    try:
        def poll():
            if not select.select([fd], [], [], 0)[0]:
                return ""
            keys = os.read(fd, 128).lower()
            if not keys or b"s" in keys or b"\x03" in keys:
                return "stop"
            if b"c" in keys:
                return "complete"
            if b"p" in keys:
                return "pause"
            return "continue" if b"\n" in keys or b"\r" in keys else ""
        yield poll
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)


class EnglishAnnouncements:
    def __init__(self, command):
        self.command = command
        self.process = None

    def __call__(self, message):
        print(message, flush=True)
        try:
            if self.process is not None and self.process.poll() is None:
                self.process.terminate()
            self.process = subprocess.Popen(
                [*self.command, message], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
        except OSError as error:
            print(f"Speech failed: {error}", file=sys.stderr, flush=True)


def speech_program():
    for name, options in (("say", ("-v", "Samantha")), ("espeak-ng", ("-v", "en")),
                          ("espeak", ("-v", "en")), ("spd-say", ("-l", "en"))):
        if path := shutil.which(name):
            return (path, *options)
    return None


def run(robot, cfg, keys, times, positions, expected_start, poll, log, damp, announce, stretch):
    import numpy as np

    dq_keys = tuple(key.removesuffix(".q") + ".dq" for key in keys)
    begin = time.monotonic()
    paused_time = 0.0
    hold_target = None

    def record(event, **fields):
        log.write(json.dumps({"event": event, "host_elapsed_s": time.monotonic() - begin, **fields}) + "\n")

    def observe():
        state = robot.observation()
        return np.array([state[k] for k in keys]), np.array([state[k] for k in dq_keys])

    def send(phase, target, trace_time=None):
        nonlocal hold_target
        hold_target = target.copy()
        command_started = time.monotonic() - begin
        robot.send(dict(zip(keys, target.tolist(), strict=True)))
        q, dq = observe()
        observed_at = time.monotonic() - begin
        record(
            "sample", phase=phase, trace_time_s=trace_time,
            host_command_started_s=command_started, host_observation_read_s=observed_at,
            target=target.tolist(), measured=q.tolist(), measured_velocity=dq.tolist(),
        )
        return q, dq

    def replay_clock():
        return time.monotonic() - paused_time

    def controls(stage):
        nonlocal paused_time
        key = poll()
        if key == "stop":
            raise EmergencyStop("Emergency stop requested from the keyboard.")
        if key == "complete":
            raise CompleteReplay()
        if key != "pause":
            return key

        started = time.monotonic()
        frozen = hold_target.copy() if hold_target is not None else None
        announce("Replay paused. Press P to resume, S for damping, or C to complete.")
        record("pause", phase=stage, target=frozen.tolist() if frozen is not None else None)
        while True:
            key = poll()
            if key == "stop":
                raise EmergencyStop("Emergency stop requested while paused.")
            if key == "complete":
                raise CompleteReplay()
            if key == "pause":
                paused_time += time.monotonic() - started
                announce(f"Replay resumed. Continuing {stage.replace('_', ' ')}.")
                record("resume", phase=stage, total_paused_s=paused_time)
                return ""
            if frozen is not None:
                send("pause", frozen)
            time.sleep(cfg.period_s)

    def phase(name, message):
        announce(message)
        record("phase", phase=name)

    def settle(name, target):
        end = replay_clock() + 2.0
        while True:
            controls(name)
            q, dq = send(name, target)
            if np.max(abs(q - target)) <= cfg.max_tracking_error and np.max(abs(dq)) <= min(0.02, cfg.max_measured_velocity):
                return
            if replay_clock() >= end:
                raise RuntimeError(f"{name} did not settle within the reviewed position tolerance.")
            time.sleep(cfg.period_s)

    def ramp(name, initial, target):
        distance = float(np.max(abs(target - initial)))
        duration = max(cfg.period_s, 2 * distance / cfg.max_velocity, math.sqrt(6 * distance / cfg.max_acceleration))
        started = replay_clock()
        while True:
            controls(name)
            u = min((replay_clock() - started) / duration, 1.0)
            send(name, initial + (target - initial) * (u*u*(3-2*u)))
            if u >= 1:
                break
            time.sleep(cfg.period_s)
        settle(name, target)

    def checkpoint(name, target, message):
        announce(message)
        record("checkpoint", phase=name, target=target.tolist())
        while controls(name) != "continue":
            send(name, target)
            time.sleep(cfg.period_s)
        record("operator_continue", phase=name)

    def validate_start(initial):
        if np.max(abs(initial - expected_start)) > cfg.max_tracking_error:
            raise ValueError("Measured starting pose differs from the reviewed starting pose.")
        if np.max(abs(positions - initial)) > cfg.max_displacement:
            raise ValueError("Trajectory exceeds reviewed displacement from the measured starting pose.")

    stopped = None
    activated = False
    early_complete = False
    fault = None
    close_error = None
    previous_handler = signal.getsignal(signal.SIGTERM)

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        announce("Controls: P to pause or resume. S or Control C for Damping. C to complete and return to stock control.")
        controls("readiness check")
        robot.connect()
        initial, _ = observe()
        validate_start(initial)
        controls("readiness check")
        phase("pre_replay", "Pre-replay. Moving the arms to the first recorded joint positions.")
        robot.activate()
        activated = True
        initial = robot.initial.copy()
        hold_target = initial.copy()
        validate_start(initial)
        ramp("pre_replay", initial, positions[0])
        checkpoint("ready_to_replay", positions[0],
                   "Pre-replay complete. Holding the first position. Press Enter to start replay.")

        phase("replay", "Replay. Starting the recorded arm trajectory.")
        started = replay_clock()
        while True:
            controls("replay")
            elapsed = min(replay_clock() - started, times[-1])
            target = np.array([np.interp(elapsed, times, values) for values in positions.T])
            send("replay", target, elapsed / stretch)
            if elapsed >= times[-1]:
                break
            time.sleep(cfg.period_s)
        settle("replay_settle", positions[-1])
        checkpoint("ready_to_return", positions[-1],
                   "Replay complete. Holding the final position. Press Enter to start the return.")

        phase("post_replay", "Post-replay. Returning the arms to their starting joint positions.")
        current, _ = observe()
        ramp("post_replay", current, initial)
        controls("post_replay")
    except CompleteReplay:
        early_complete = True
        record("operator_complete")
    except (EmergencyStop, KeyboardInterrupt) as error:
        stopped = str(error) or "Emergency stop requested by interrupt."
        announce("Emergency stop. Stopping arm replay and requesting Damping mode.")
        record("emergency_stop", reason=stopped)
    except Exception as error:
        fault = error
        if activated:
            announce("Replay fault. Stopping arm replay and requesting Damping mode.")
        record("fault", detail=str(error))
    finally:
        try:
            try:
                if stopped is None and fault is None:
                    announce("Completing replay. Releasing the arms to the stock controller.")
            finally:
                robot.close()
        except (Exception, KeyboardInterrupt) as error:
            close_error = str(error) or "Interrupted while releasing arm control."
            record("release_error", detail=close_error)
        try:
            if stopped is not None or (activated and (fault is not None or close_error is not None)):
                try:
                    damp()
                except Exception as error:
                    record("damping_command_failed", detail=str(error))
                    raise
                record("damping_command_completed")
        finally:
            signal.signal(signal.SIGTERM, previous_handler)

    if close_error is not None:
        raise RuntimeError(close_error)
    if fault is not None:
        raise fault
    if stopped is not None:
        raise EmergencyStop(stopped)
    record("complete", early=early_complete, stock_release_requested=activated)
