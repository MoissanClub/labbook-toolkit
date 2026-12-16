"""Read-only replay telemetry. No SDK publisher, keyboard or control policy."""

from collections import deque
from threading import Condition, Thread
import time

from g1_measurement import ModeSample, mode_fields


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

    def feedback(self, observation):
        # Retain an immutable LowState reference. Copy vectors only on the log thread.
        with self._condition:
            self._feedback = observation

    def written(self, weight, finished):
        """Successful local writes are evidence of requests, not robot acceptance."""
        with self._condition:
            changed = self._weight != weight
            self._weight, self._written = weight, finished
            if changed and weight in (0., 1.) and self._begin is not None:
                self._enqueue("arm_weight_written", self._snapshot(time.monotonic(), self._begin))

    def receive(self, sample):
        with self._condition:
            measurement = ModeSample.read(sample)
            now = measurement.received
            # Preserve expiry even if the worker was delayed across a packet gap.
            if self.latest is not None:
                self._observe(now)
            self.latest = measurement
            self._observe(now)
            return measurement

    def _snapshot(self, now, begin):
        return mode_fields(self.latest, now, begin, self.max_age_s)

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
                fields = dict(fields, **feedback.fields(self._begin))
            result.append((event, fields))
        return result, dropped

    def snapshot_at_receipt(self, begin):
        # Serialize the LowState timestamp with incoming mode packets.
        with self._condition:
            now = time.monotonic()
            return now, self._snapshot(now, begin)

    def snapshot(self, begin):
        return self.snapshot_at_receipt(begin)[1]

    def __call__(self):
        sample = self.snapshot(0)
        return sample["pair"] if sample["status"] == "fresh" else None
