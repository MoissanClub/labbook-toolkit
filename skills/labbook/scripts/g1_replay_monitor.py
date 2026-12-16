"""Read-only replay telemetry. No SDK publisher, keyboard or control policy."""

from collections import deque
from threading import Condition, Thread
import time


def body_measurement(state):
    """Copy the 29 body motor slots from one LowState, excluding the arm weight slot."""
    motors = state.motor_state[:29]
    if len(motors) != 29:
        raise ValueError("G1 feedback is missing body motor slots.")
    return {
        "body_measured_rad": [m.q for m in motors],
        "body_measured_velocity_rad_s": [m.dq for m in motors],
        "body_estimated_torque_nm": [m.tau_est for m in motors],
        "pelvis_quaternion_wxyz": list(state.imu_state.quaternion),
    }


def sample_feedback(robot, keys, dq_keys, begin):
    """One coherent SDK read for both runners, with separate feedback and read clocks."""
    import numpy as np

    with robot.lock:
        state = robot.observation()
        observed_at = time.monotonic() - begin
        tick = robot.tick
        body = body_measurement(robot.state)
        received_at = robot.state_at - begin
        roll, pitch = robot.state.imu_state.rpy[:2]
        weight = robot.transport.last_active_weight
        applied = robot.previous.tolist()
        timing = {}
        if getattr(robot.transport, "last_write_finished", None) is not None:
            timing = {"sdk_write_count": robot.transport.write_count,
                      "sdk_last_write_started_s": robot.transport.last_write_started - begin,
                      "sdk_last_write_finished_s": robot.transport.last_write_finished - begin}
    q = np.array([state[k] for k in keys])
    dq = np.array([state[k] for k in dq_keys])
    sample = dict(host_observation_read_s=observed_at, host_state_received_s=received_at,
                  measured=q.tolist(), measured_velocity=dq.tolist(), robot_tick=tick,
                  pelvis_roll_rad=float(roll), pelvis_pitch_rad=float(pitch),
                  last_sdk_command=applied, sdk_weight=weight, **body, **timing,
                  measured_torque=[state[k.removesuffix(".q") + ".tau"] for k in keys])
    return q, dq, sample


def describe(fsm):
    pair = fsm["pair"]
    value = "unknown" if pair is None else f"{pair[0]}/{pair[1]}"
    return f"{value} ({fsm['status']})"


class SportModeReader:
    """Capture edges on the DDS callback, including ones between control cycles.

    A display worker reports changes even while activate() blocks. The controller
    drains its own queue for the JSONL log and reads the latest state directly.
    Terminal I/O must never hold the callback lock or determine gate freshness.
    """

    max_age_s = 0.25

    def __init__(self, *, display=False):
        self.display = display
        self.latest = None
        self._condition = Condition()
        self._events = deque(maxlen=256)
        self._display = deque(maxlen=256)
        self._dropped = 0
        self._previous = None
        self._feedback = None
        self._phase = "readiness"
        self._weight = self._written = None
        self._begin = None
        self._closed = False
        self._worker = None

    def start(self, begin):
        with self._condition:
            self._begin = begin
            self._observe(time.monotonic())
        if not self.display:
            return
        self._worker = Thread(target=self._report, name="g1-mode-monitor", daemon=True)
        self._worker.start()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify()
        if self._worker is not None:
            self._worker.join(timeout=1.)

    def phase(self, name):
        with self._condition:
            self._phase = name

    def feedback(self, state, received):
        # Retain an immutable LowState reference. Copy vectors only on the log thread.
        with self._condition:
            self._feedback = (state, received)

    def written(self, weight, finished):
        """Successful local writes are evidence of requests, not robot acceptance."""
        with self._condition:
            changed = self._weight != weight
            self._weight, self._written = weight, finished
            if changed and weight in (0., 1.) and self._begin is not None:
                self._enqueue("arm_weight_written", self._snapshot(time.monotonic(), self._begin))

    def receive(self, sample):
        with self._condition:
            now = time.monotonic()
            # Preserve expiry even if the worker was delayed across a packet gap.
            if self.latest is not None:
                self._observe(now)
            self.latest = (now, time.time_ns(), (sample.fsm_id, sample.fsm_mode))
            self._observe(now)

    def _snapshot(self, now, begin):
        if self.latest is None:
            received = unix_ns = pair = age = None
            status = "missing"
        else:
            stamp, unix_ns, pair = self.latest
            received, age = stamp - begin, now - stamp
            status = "fresh" if age <= self.max_age_s else "stale"
        return dict(pair=pair, status=status, received_host_s=received, received_unix_ns=unix_ns,
                    read_host_s=now - begin, age_s=age, max_age_s=self.max_age_s)

    def _enqueue(self, event, fsm):
        fields = dict(phase=self._phase, fsm=fsm, sdk_weight=self._weight,
                      sdk_write_finished_s=None if self._written is None else self._written - self._begin)
        if len(self._events) == self._events.maxlen:
            self._dropped += 1
        self._events.append((event, fields, self._feedback))
        if self.display:
            self._display.append((event, fields))
            self._condition.notify()

    def _observe(self, now):
        if self._begin is None or self._closed:
            return
        fsm = self._snapshot(now, self._begin)
        key = (fsm["pair"], fsm["status"])
        if key != self._previous:
            self._previous = key
            self._enqueue("locomotion_mode_change", fsm)

    def _report(self):
        while True:
            with self._condition:
                self._observe(time.monotonic())
                if not self._display:
                    if self._closed:
                        return
                    self._condition.wait(timeout=.02)
                    continue
                event, fields = self._display.popleft()
            fsm = fields["fsm"]
            weight = fields["sdk_weight"]
            prefix = "FSM update" if event == "locomotion_mode_change" else "Arm command"
            try:
                print(f"[{fsm['read_host_s']:.6f}s {fields['phase']}] {prefix}: "
                      f"{describe(fsm)}, last SDK weight {weight if weight is not None else 'unknown'}",
                      flush=True)
            except OSError:
                # Display loss must not suppress the controller's checks or log.
                return

    def drain(self):
        with self._condition:
            self._observe(time.monotonic())
            events, dropped = list(self._events), self._dropped
            self._events.clear()
            self._dropped = 0
        result = []
        for event, fields, feedback in events:
            if feedback is not None:
                state, received = feedback
                roll, pitch = state.imu_state.rpy[:2]
                fields = dict(fields, robot_tick=int(state.tick), host_state_received_s=received - self._begin,
                              pelvis_roll_rad=float(roll), pelvis_pitch_rad=float(pitch), **body_measurement(state))
            result.append((event, fields))
        return result, dropped

    def snapshot(self, begin):
        with self._condition:
            return self._snapshot(time.monotonic(), begin)

    def __call__(self):
        sample = self.snapshot(0)
        return sample["pair"] if sample["status"] == "fresh" else None
