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


HOME_TOLERANCE = 0.05
HOME_TIMEOUT = 5.0
WEIGHT_INTERVAL = 0.02
WEIGHT_STEPS = 100
REGULAR_STANDING = (501, 0)
HANDOFF = {
    "required_motion_mode": "Regular",
    "home_target_rad": [0.0] * 14, "home_tolerance_rad": HOME_TOLERANCE,
    "home_timeout_s": HOME_TIMEOUT, "weight_intervals": WEIGHT_STEPS,
    "weight_interval_s": WEIGHT_INTERVAL, "on_active_failure": "request_damping",
}


class HandoffTransport:
    """Set the arm weight before the pinned transport computes the packet CRC."""

    def __init__(self, transport, weight_slot):
        self.transport = transport
        self.weight_slot = weight_slot
        # Requested/last active weight are accessed under the SDK publisher lock.
        self.fade_started = None
        self.weight_writes = []
        self.last_active_weight = None

    def connect(self, config, callback):
        self.transport.connect(config, callback)

    def enable_writer(self):
        self.transport.enable_writer()

    def wait_ready(self, disabled_command):
        self.transport.wait_ready(disabled_command)

    def write(self, command):
        slot = command.motor_cmd[self.weight_slot]
        active_packet = slot.q == 1.0
        fade_step = None
        if active_packet and self.fade_started is not None:
            # Tie the weight to the monotonic clock without skipping levels if a
            # write runs late. Only the SDK publisher advances this sequence.
            due = int((time.monotonic() - self.fade_started) / WEIGHT_INTERVAL)
            fade_step = min(len(self.weight_writes), due, WEIGHT_STEPS)
            slot.q = (WEIGHT_STEPS - fade_step) / WEIGHT_STEPS
        self.transport.write(command)
        if active_packet:
            self.last_active_weight = slot.q
            if fade_step == len(self.weight_writes):
                self.weight_writes.append((time.monotonic() - self.fade_started, slot.q))

    def close(self):
        self.transport.close()


def validate_home(cfg, initial, return_from):
    import numpy as np

    if np.any(np.asarray(cfg.lower) > 0) or np.any(np.asarray(cfg.upper) < 0):
        raise ValueError("Zero home is outside the reviewed joint bounds.")
    if np.max(np.abs(initial)) > cfg.max_displacement:
        raise ValueError("Zero home exceeds reviewed displacement from the acquisition pose.")
    if np.max(np.abs(return_from)) >= HOME_TOLERANCE + HOME_TIMEOUT * cfg.max_velocity:
        raise ValueError("Reviewed speed cannot reach the home tolerance within five seconds.")


def controlled_release(robot, cfg, keys, send, poll, record, announce):
    import numpy as np

    zero = np.zeros(len(keys))

    def update(phase):
        if poll() == "stop":
            raise EmergencyStop("Operator stopped the stock-controller handback.")
        return send(phase, zero)[0]

    announce("Returning both arms to zero. S requests Damping.")
    started = time.monotonic()
    while True:
        measured = update("return_home")
        now = time.monotonic()
        if now - started >= HOME_TIMEOUT:
            raise RuntimeError("Both arms did not reach zero within five seconds.")
        if np.all(np.abs(measured) < HOME_TOLERANCE):
            break
        time.sleep(cfg.period_s)

    record("home_reached", measured=measured.tolist(), duration_s=now - started)
    announce("Arms at home. Handing arm control back to stock over about two seconds.")
    with robot.lock:
        robot.transport.fade_started = time.monotonic()
    last_count = 0
    last_progress = time.monotonic()
    while True:
        update("handoff")
        with robot.lock:
            writes = robot.transport.weight_writes[last_count:]
        for written_at, weight in writes:
            record("handoff_weight_written", weight=weight, fade_elapsed_s=written_at)
        last_count += len(writes)
        if last_count == WEIGHT_STEPS + 1:
            break
        now = time.monotonic()
        if writes:
            last_progress = now
        elif now - last_progress > WEIGHT_INTERVAL + cfg.command_timeout_s:
            raise RuntimeError("Arm publisher stalled during handoff.")
        time.sleep(cfg.period_s)
    record("normal_release_complete", final_weight=0.0)


def wait_regular(read_mode, controls, record, announce):
    previous = object()
    while True:
        mode = read_mode()
        if mode != previous:
            record("locomotion_mode_check", observed=mode, required=REGULAR_STANDING)
            if mode == REGULAR_STANDING:
                return
            if mode is None:
                announce("Waiting for fresh locomotion feedback. C cancels replay.")
            elif mode[0] == REGULAR_STANDING[0]:
                announce(f"Regular mode, submode {mode[1]}. Bring the robot to stationary standing. Waiting for submode zero.")
            else:
                announce(f"Locomotion FSM {mode[0]}, submode {mode[1]}. Use the controller to put the robot in Regular mode and stand still. Waiting for 501, zero.")
            previous = mode
        controls("waiting for Regular mode")
        time.sleep(0.05)


def run(robot, cfg, keys, times, positions, expected_start, poll, log, damp, announce, stretch, stage="replay",
        *, read_mode):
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
        with robot.lock:
            state = robot.observation()
            observed_at = time.monotonic() - begin
            tick = robot.tick
            weight = robot.transport.last_active_weight
            applied = robot.previous.tolist()
        q = np.array([state[k] for k in keys])
        dq = np.array([state[k] for k in dq_keys])
        record(
            "sample", phase=phase, trace_time_s=trace_time,
            host_command_started_s=command_started, host_observation_read_s=observed_at,
            target=target.tolist(), measured=q.tolist(), measured_velocity=dq.tolist(),
            robot_tick=tick, last_sdk_command=applied, sdk_weight=weight,
            measured_torque=[state[k.removesuffix(".q") + ".tau"] for k in keys],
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

    def validate_acquisition(initial):
        validate_home(cfg, initial, initial if stage == "hold" else positions)
        if stage != "hold":
            validate_start(initial)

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
        wait_regular(read_mode, controls, record, announce)
        robot.connect()
        while True:
            wait_regular(read_mode, controls, record, announce)
            validate_acquisition(observe()[0])
            announce("Regular mode confirmed. Check the clear return path to zero. Press Enter to acquire arm control at the current measured pose.")
            while read_mode() == REGULAR_STANDING:
                if controls("readiness check") == "continue":
                    break
                time.sleep(0.05)
            else:
                continue
            validate_acquisition(observe()[0])
            if read_mode() == REGULAR_STANDING:
                record("locomotion_mode_at_acquisition", observed=REGULAR_STANDING)
                break
        robot.activate()
        activated = True
        initial = robot.initial.copy()
        hold_target = initial.copy()
        record("acquired", measured=initial.tolist())
        validate_acquisition(initial)
        try:
            if stage == "hold":
                phase("authority_hold", "Holding the measured acquisition pose for three seconds.")
                started = replay_clock()
                while replay_clock() - started < 3.0:
                    controls("authority_hold")
                    send("authority_hold", initial)
                    time.sleep(cfg.period_s)
            else:
                phase("pre_replay", "Moving to the first recorded pose.")
                ramp("pre_replay", initial, positions[0])
                if stage == "replay":
                    checkpoint("ready_to_replay", positions[0], "Holding the first pose. Press Enter to replay.")
                    phase("replay", "Starting the recorded trajectory.")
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
                checkpoint("ready_to_return", positions[-1], "Holding position. Press Enter to start the return.")
        except CompleteReplay:
            early_complete = True
            record("operator_complete")

        controlled_release(robot, cfg, keys, send, poll, record, announce)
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
        record("fault", detail=str(error), sdk_context=robot.fault_context)
    finally:
        try:
            try:
                if stopped is None and fault is None:
                    announce("Closing the replay session.")
            finally:
                robot.close()
        except (Exception, KeyboardInterrupt) as error:
            close_error = str(error) or "Interrupted while releasing arm control."
            record("release_error", detail=close_error)
        try:
            if stopped is not None or ((activated or robot.writer) and (fault is not None or close_error is not None)):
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
