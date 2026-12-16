"""Operator-facing phases for the reviewed G1 arm SDK."""

from collections import namedtuple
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

from g1_replay_monitor import SportModeReader, body_measurement, describe, sample_feedback

from replay_core import ReplayTrajectory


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


class PelvisTiltDiagnostics:
    """Attach the triggering IMU sample to a tilt fault from the pinned SDK."""

    def _check_state(self, state):
        try:
            return super()._check_state(state)
        except RuntimeError as error:
            if str(error) == "Pelvis tilt exceeds the reviewed live-gravity envelope":
                roll, pitch = state.imu_state.rpy[:2]
                self.fault_context = {
                    "reason": "pelvis_tilt", "robot_tick": int(state.tick),
                    "pelvis_roll_rad": float(roll), "pelvis_pitch_rad": float(pitch),
                    "limit_rad": self.config.max_tilt_rad,
                }
            if self.fault_context is not None:
                self.fault_context.update(robot_tick=int(state.tick), **body_measurement(state))
            raise


# The pinned Arm SDK reads these fields from LowState. Snapshot them at receipt so
# repeated SDK deepcopy() calls under the publisher lock can share immutable data.
_Motor = namedtuple("_Motor", "q dq tau_est")
_IMU = namedtuple("_IMU", "quaternion rpy")


class ReplayState(namedtuple("_ReplayState", "tick mode_pr mode_machine motor_state imu_state")):
    __slots__ = ()

    @classmethod
    def from_message(cls, message):
        imu = message.imu_state
        return cls(message.tick, message.mode_pr, message.mode_machine,
                   tuple(_Motor(m.q, m.dq, m.tau_est) for m in message.motor_state),
                   _IMU(tuple(imu.quaternion), tuple(imu.rpy)))

    def __deepcopy__(self, memo):
        return self


class HandoffTransport:
    """Set the arm weight before the pinned transport computes the packet CRC."""

    def __init__(self, transport, weight_slot, *, compact_feedback=False):
        self.transport = transport
        self.weight_slot = weight_slot
        self.compact_feedback = compact_feedback
        self.write_count = 0
        self.monitor = None
        self.capture = None
        self.last_write_started = self.last_write_finished = None
        # Requested/last active weight are accessed under the SDK publisher lock.
        self.fade_started = None
        self.weight_writes = []
        self.last_active_weight = None

    def connect(self, config, callback):
        if self.compact_feedback or self.monitor is not None or self.capture is not None:
            def receive(message):
                received = time.monotonic()
                state = ReplayState.from_message(message)
                if self.monitor is not None:
                    self.monitor.feedback(state, received)
                if self.capture is not None:
                    self.capture.observation(state, message.imu_state, received, getattr(self.transport, "sim", None))
                callback(state if self.compact_feedback else message)
            self.transport.connect(config, receive)
        else:
            self.transport.connect(config, callback)

    def enable_writer(self):
        self.transport.enable_writer()

    def wait_ready(self, disabled_command):
        started = time.monotonic()
        self.transport.wait_ready(disabled_command)
        self._sent(disabled_command, started, time.monotonic())

    def _sent(self, command, started, finished):
        if self.monitor is not None:
            self.monitor.written(command.motor_cmd[self.weight_slot].q, finished)
        if self.capture is not None:
            self.capture.packet(command, started, finished, getattr(self.transport, "sim", None))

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
        started = time.monotonic()
        self.transport.write(command)
        self.last_write_finished = time.monotonic()
        self.last_write_started = started
        self.write_count += 1
        self._sent(command, started, self.last_write_finished)
        if active_packet:
            self.last_active_weight = slot.q
            if fade_step == len(self.weight_writes):
                self.weight_writes.append((time.monotonic() - self.fade_started, slot.q))

    def close(self):
        self.transport.close()


def validate_path(cfg, targets, home, *, acquisition=None):
    """Validate the path bounds offline, then the actual displacement envelope on acquisition."""
    import numpy as np

    points = np.vstack((targets, home))
    if points.shape[1] != 14 or not np.isfinite(points).all():
        raise ValueError("Replay and home require 14 finite arm joint angles.")
    if np.any(points < cfg.lower) or np.any(points > cfg.upper):
        raise ValueError("A trace or home target is outside the reviewed joint bounds.")
    if acquisition is None:
        # Every target must fit within +/- max_displacement of one possible start.
        if np.any(np.ptp(points, axis=0) > 2 * cfg.max_displacement):
            raise ValueError("No acquisition pose can cover both trace and home within the reviewed displacement.")
        return
    acquisition = np.asarray(acquisition)
    if (acquisition.shape != (14,) or not np.isfinite(acquisition).all()
            or np.any(acquisition < cfg.lower) or np.any(acquisition > cfg.upper)):
        raise ValueError("Invalid measured acquisition pose or outside the reviewed joint bounds.")
    if np.any(np.abs(points - acquisition) > cfg.max_displacement):
        raise ValueError("Trace or home exceeds reviewed displacement from the live acquisition pose.")


def phase_bounds(cfg, start, end, margin):
    """Limit each joint to this phase's endpoints and margin within its absolute bounds."""
    import numpy as np

    return (np.maximum(cfg.lower, np.minimum(start, end) - margin),
            np.minimum(cfg.upper, np.maximum(start, end) + margin))


def validate_motion_limits(cfg, limits, points):
    import numpy as np

    for field in ("target_duration_s", "transition_velocity_rad_s", "transition_acceleration_rad_s2", "trace_displacement_rad"):
        value = limits[field]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Expected a positive finite {field}.")
    if "trace_tracking_margin_rad" in limits:
        margin = limits["trace_tracking_margin_rad"]
        if type(margin) not in (int, float) or not 0 < margin <= min(cfg.max_tracking_error, limits["trace_displacement_rad"]):
            raise ValueError("Per-joint trace margin must fit the tracking and excursion limits.")
    if (limits["transition_velocity_rad_s"] > cfg.max_velocity
            or limits["transition_acceleration_rad_s2"] > cfg.max_acceleration):
        raise ValueError("Transition rates exceed the reviewed SDK limits.")
    span = np.max(np.asarray(cfg.upper) - cfg.lower)
    if cfg.max_displacement != span:
        raise ValueError("The SDK session displacement must match the widest reviewed joint range.")
    low, high = phase_bounds(cfg, points[0], points[0], limits["trace_displacement_rad"])
    if np.any(points < low) or np.any(points > high):
        raise ValueError("The recorded trace exceeds its reviewed displacement from frame one.")


def validate_home(cfg, initial, return_from, home=None):
    """The hold-only stage retains its direct five-second return."""
    import numpy as np

    home = np.asarray(HANDOFF["home_target_rad"] if home is None else home)
    validate_path(cfg, return_from, home, acquisition=initial)
    if np.max(np.abs(return_from - home)) >= HOME_TOLERANCE + HOME_TIMEOUT * cfg.max_velocity:
        raise ValueError("Reviewed speed cannot reach the home tolerance within five seconds.")


def controlled_release(robot, cfg, keys, send, poll, record, announce, home=None):
    import numpy as np

    home = np.asarray(HANDOFF["home_target_rad"] if home is None else home)

    def update(phase):
        if poll() == "stop":
            raise EmergencyStop("Operator stopped the stock-controller handback.")
        return send(phase, home)[0]

    announce("Returning both arms to the reviewed home pose. S requests Damping.")
    started = time.monotonic()
    while True:
        measured = update("return_home")
        now = time.monotonic()
        if now - started >= HOME_TIMEOUT:
            raise RuntimeError("Both arms did not reach home within five seconds.")
        if np.all(np.abs(measured - home) < HOME_TOLERANCE):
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


class ModeLog:
    """Replay-side alert policy. Only explicit gates decide whether to proceed."""

    def __init__(self, reader, begin, record):
        self.reader = reader
        self.begin = begin
        self.record = record
        self.last_decision = None
        self.monitor = reader if isinstance(reader, SportModeReader) else None
        self.warning = None
        self.capture_warned = False
        self.capture = None
        self.phase = "readiness"

    def attach(self, robot, announce, *, ordered=False):
        self.announce = announce
        self.ordered = ordered
        self.capture = getattr(getattr(robot, "transport", None), "capture", None)
        if self.capture is not None:
            self.capture.bind(self.begin, self.snapshot)
        if self.monitor is not None:
            self.monitor.start(self.begin)
            robot.transport.monitor = self.monitor

    def update(self, phase=None, *, quiet=False):
        """Run on the controller thread, without blocking the SDK callback."""
        if phase is not None and phase != self.phase:
            self.phase = phase
            if self.capture is not None:
                self.capture.phase = phase
                self.capture.source_time = None
            if self.monitor is not None:
                self.monitor.phase(phase)
        if self.capture is not None and self.capture.error is not None and not self.capture_warned:
            self.capture_warned = True
            self.record("measurement_error", phase=self.phase, detail=self.capture.error)
            if not quiet:
                self.announce("Warning. Replay measurements are incomplete.")
        if self.monitor is None:
            return
        events, dropped = self.monitor.drain()
        if dropped:
            self.record("monitor_overflow", dropped=dropped, phase=self.phase)
        for event, fields in events:
            self.record(event, **fields)
            if event != "locomotion_mode_change" or fields["phase"] in (
                    "readiness", "await_acquisition", "acquisition"):
                continue
            fsm = fields["fsm"]
            if fsm["status"] == "fresh" and fsm["pair"] == REGULAR_STANDING:
                if self.warning is None:
                    continue
                self.warning = None
                message = "Fresh FSM 501/0 restored."
                if self.ordered and self.phase == "ready_to_replay":
                    message += " Press Enter to recheck and replay."
                action = "cleared"
            else:
                self.warning = fsm
                message = f"Warning during {fields['phase'].replace('_', ' ')}. FSM {describe(fsm)}."
                if self.ordered and fields["phase"] in ("activating", "pre_replay", "between_traces", "ready_to_replay"):
                    message += " Playback requires fresh 501/0."
                if self.ordered and fields["phase"] == "ready_to_replay":
                    message += " Enter while blocked requests Damping. C returns home."
                action = "warning"
            self.record("locomotion_mode_alert", action=action, message=message, **fields)
            if not quiet:
                self.announce(message)

    def prompt(self, phase, message):
        self.update(phase)
        if self.ordered and phase == "ready_to_replay" and self.warning is not None:
            return (f"Holding the first pose. FSM {describe(self.warning)}. Playback blocked. "
                    "Enter while blocked requests Damping. C returns home.")
        return message

    def snapshot(self):
        if hasattr(self.reader, "snapshot"):
            return self.reader.snapshot(self.begin)
        # Offline rehearsals use a synthetic constant mode, without DDS timestamps.
        return dict(pair=self.reader(), status="synthetic", read_host_s=time.monotonic() - self.begin,
                    received_host_s=None, received_unix_ns=None, age_s=None, max_age_s=None)

    def check(self, phase="readiness"):
        self.update(phase)
        fsm = self.snapshot()
        observed = fsm["pair"] if fsm["status"] in ("fresh", "synthetic") else None
        self.last_decision = dict(phase=phase, fsm=fsm, observed=observed, required=REGULAR_STANDING,
                                  passed=observed == REGULAR_STANDING)
        self.record("locomotion_mode_decision", **self.last_decision)
        return observed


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


def run(robot, cfg, keys, times, positions, poll, log, damp, announce, stretch, stage="replay",
        *, read_mode, home=None, motion_limits=None, trajectory=None):
    import numpy as np

    input_is_stretched = trajectory is None
    if input_is_stretched:
        trajectory = ReplayTrajectory(list(zip(times, positions, strict=True)))

    home = np.asarray(HANDOFF["home_target_rad"] if home is None else home)
    dq_keys = tuple(key.removesuffix(".q") + ".dq" for key in keys)
    begin = time.monotonic()
    paused_time = 0.0
    hold_target = None

    def record(event, **fields):
        log.write(json.dumps({"event": event, "host_elapsed_s": time.monotonic() - begin, **fields}) + "\n")

    mode_log = ModeLog(read_mode, begin, record)

    def observe():
        state = robot.observation()
        return np.array([state[k] for k in keys]), np.array([state[k] for k in dq_keys])

    def send(phase, target, trace_time=None):
        nonlocal hold_target
        mode_log.update(phase)
        hold_target = target.copy()
        command_started = time.monotonic() - begin
        robot.send(dict(zip(keys, target.tolist(), strict=True)))
        if mode_log.capture is not None:
            mode_log.capture.source_time = trace_time
        q, dq, sample = sample_feedback(robot, keys, dq_keys, begin)
        fsm = mode_log.snapshot()
        record("sample", phase=phase, trace_time_s=trace_time, fsm=fsm,
               host_command_started_s=command_started, target=target.tolist(), **sample)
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
        mode_log.update(name)
        announce(message)
        record("phase", phase=name)

    def set_motion_bounds(name, start, end, margin, velocity, acceleration):
        low, high = phase_bounds(cfg, start, end, margin)
        if name == "trace" and "trace_tracking_margin_rad" in motion_limits:
            # A larger left-arm gesture must not grant the same travel to the held right arm.
            tracking_margin = motion_limits["trace_tracking_margin_rad"]
            low = np.maximum(low, np.min(positions, axis=0) - tracking_margin)
            high = np.minimum(high, np.max(positions, axis=0) + tracking_margin)
        # The pinned SDK owns a private config copy. Its publisher, send() and
        # feedback guards read these bounds under the same lock.
        with robot.lock:
            robot.config.lower = low.tolist()
            robot.config.upper = high.tolist()
            robot.config.max_velocity = velocity
            robot.config.max_acceleration = acceleration
        record("motion_bounds", phase=name, lower_rad=low.tolist(), upper_rad=high.tolist(),
               max_velocity_rad_s=velocity, max_acceleration_rad_s2=acceleration)

    def settle(name, target):
        end = replay_clock() + 2.0
        tolerance = cfg.max_tracking_error
        if name == "pre_replay":
            tolerance = min(tolerance, motion_limits.get("trace_tracking_margin_rad", motion_limits["trace_displacement_rad"]))
        while True:
            controls(name)
            q, dq = send(name, target)
            if np.max(abs(q - target)) <= tolerance and np.max(abs(dq)) <= min(0.02, cfg.max_measured_velocity):
                return
            if replay_clock() >= end:
                raise RuntimeError(f"{name} did not settle within the reviewed position tolerance.")
            time.sleep(cfg.period_s)

    def ramp(name, initial, target):
        distance = float(np.max(abs(target - initial)))
        velocity = motion_limits["transition_velocity_rad_s"]
        acceleration = motion_limits["transition_acceleration_rad_s2"]
        set_motion_bounds(name, initial, target, cfg.max_tracking_error, velocity, acceleration)
        # Cubic smoothstep has peak speed 1.5*d/T and peak acceleration 6*d/T².
        duration = max(motion_limits["target_duration_s"], 1.5 * distance / velocity,
                       math.sqrt(6 * distance / acceleration))
        record("transition", phase=name, start_rad=initial.tolist(), target_rad=target.tolist(),
               duration_s=duration, target_duration_s=motion_limits["target_duration_s"])
        started = previous_time = replay_clock()
        elapsed = 0.0
        requested = measured = initial
        stalled_since = None
        # Keep the next request within the final settling tolerances of live feedback.
        pose_margin = motion_limits.get("trace_tracking_margin_rad", motion_limits["trace_displacement_rad"])
        lead_limit = min(cfg.max_tracking_error, pose_margin
                         if name == "pre_replay" else HOME_TOLERANCE)
        while True:
            if name == "return_home_ramp":
                if poll() == "stop":
                    raise EmergencyStop("Operator stopped the return to standing home.")
            else:
                controls(name)
            now = replay_clock()
            dt = max(0.0, now - previous_time)
            previous_time = now
            if dt > cfg.command_timeout_s:
                raise RuntimeError(f"{name} command deadline missed.")
            next_elapsed = min(duration, elapsed + dt)
            u = next_elapsed / duration
            candidate = target if u == 1.0 else initial + (target - initial) * (u*u*(3-2*u))
            if np.max(abs(candidate - measured)) <= lead_limit:
                elapsed, requested = next_elapsed, candidate
                stalled_since = None
            elif stalled_since is None:
                stalled_since = now
            elif now - stalled_since >= 2.0:
                raise RuntimeError(f"{name} could not track the ramp within the reviewed tolerance.")
            measured, _ = send(name, requested)
            if elapsed == duration or distance == 0:
                record("ramp_target_sent", phase=name, elapsed_s=replay_clock() - started,
                       requested_duration_s=duration)
                break
            time.sleep(cfg.period_s)

    def checkpoint(name, target, message):
        announce(mode_log.prompt(name, message))
        record("checkpoint", phase=name, target=target.tolist())
        while controls(name) != "continue":
            send(name, target)
            time.sleep(cfg.period_s)
        record("operator_continue", phase=name)

    def validate_acquisition(initial):
        if stage == "hold":
            validate_home(cfg, initial, initial, home)
        else:
            validate_path(cfg, positions, home, acquisition=initial)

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
        mode_log.attach(robot, announce)
        announce("Controls: P to pause or resume. S or Control C for Damping. C to complete and return to stock control.")
        controls("readiness check")
        wait_regular(mode_log.check, controls, record, announce)
        robot.connect()
        while True:
            wait_regular(mode_log.check, controls, record, announce)
            validate_acquisition(observe()[0])
            announce("Regular mode confirmed. Check the clear return path to home. Press Enter to acquire arm control at the current measured pose.")
            while mode_log.check("await_acquisition") == REGULAR_STANDING:
                if controls("readiness check") == "continue":
                    record("operator_continue", phase="acquisition")
                    break
                time.sleep(0.05)
            else:
                continue
            validate_acquisition(observe()[0])
            if mode_log.check("acquisition") == REGULAR_STANDING:
                record("locomotion_mode_at_acquisition", observed=REGULAR_STANDING)
                break
        mode_log.update("activating")
        robot.activate()
        activated = True
        initial = robot.initial.copy()
        hold_target = initial.copy()
        record("acquired", measured=initial.tolist())
        mode_log.update("acquired")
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
                settle("pre_replay", positions[0])
                set_motion_bounds("trace", positions[0], positions[0], motion_limits["trace_displacement_rad"],
                                  cfg.max_velocity, cfg.max_acceleration)
                if stage == "replay":
                    checkpoint("ready_to_replay", positions[0], "Holding the first pose. Press Enter to replay.")
                    phase("replay", "Starting the recorded trajectory.")
                    started = replay_clock()
                    while True:
                        controls("replay")
                        elapsed = min(replay_clock() - started, trajectory.duration)
                        target = np.asarray(trajectory.target_at(elapsed))
                        send("replay", target, elapsed / stretch if input_is_stretched else trajectory.source_elapsed(elapsed))
                        if elapsed >= trajectory.duration:
                            break
                        time.sleep(cfg.period_s)
                    settle("replay_settle", positions[-1])
                checkpoint("ready_to_return", positions[-1], "Holding position. Press Enter to start the return.")
        except CompleteReplay:
            early_complete = True
            record("operator_complete")

        if stage != "hold":
            phase("return_home_ramp", "Moving from the current arm pose to the reviewed home pose.")
            ramp("return_home_ramp", observe()[0], home)
        controlled_release(robot, cfg, keys, send, poll, record, announce, home)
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
        record("fault", detail=str(error), sdk_context=robot.fault_context,
               last_mode_decision=mode_log.last_decision)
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
            mode_log.update(quiet=True)

    if close_error is not None:
        raise RuntimeError(close_error)
    if fault is not None:
        raise fault
    if stopped is not None:
        raise EmergencyStop(stopped)
    record("complete", early=early_complete, stock_release_requested=activated)
