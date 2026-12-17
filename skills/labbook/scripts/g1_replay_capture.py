"""Persist G1 replay measurements without doing file I/O on DDS or SDK threads."""
from contextlib import contextmanager
import hashlib
import json
from queue import Full, Queue
from threading import Thread

from g1_measurement import command_fields
from trace_bundle import host_clock_origin, open_trace_bundle


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def save_scene(sim, directory):
    from trace_bundle import save_mujoco_scene
    save_mujoco_scene(sim.mj, sim.model, sim.data, directory, sim.substeps)


class ReplayCapture:
    """Copy mutable packet fields at the transport boundary. One writer owns the files."""

    def __init__(self, bundle, slots, weight_slot, measurement=None):
        self.measurement = measurement
        if measurement:
            bundle.manifest.update(measurement.expected, observation_owner="independent_dds",
                                   measurement_review="pending")
        self.bundle = bundle
        self.slots = slots
        self.weight_slot = weight_slot
        self.pending = Queue(maxsize=8192)
        self.worker = Thread(target=self._write, name="g1-trace-writer", daemon=True)
        self.error = None
        self.timing = {}
        self.phase = "readiness"
        self.segment = 0
        self.source_time = None

    def bind(self, begin):
        self.begin = begin
        self.bundle.manifest.update(host_clock_origin(begin))

    @contextmanager
    def recording(self):
        """Stop producers before leaving this scope, then flush pending packets."""
        self.worker.start()
        try:
            yield self
        finally:
            self.pending.put(None)
            self.worker.join()
            self.bundle.manifest["host_timing"] = self.timing
            if self.error is not None:
                self.bundle.manifest["capture_error"] = self.error
            if self.measurement:
                try:
                    self.measurement.check()
                except RuntimeError as error:
                    self.bundle.manifest["measurement_error"] = str(error)
                    self.error = self.error or str(error)
        if self.error is not None:
            raise RuntimeError(f"Replay measurement failed: {self.error}")

    def _put(self, stream, stamp, fields):
        try:
            self.pending.put_nowait((stream, stamp - self.begin, fields))
        except Full:
            self.error = "Trace writer queue overflow. Capture is incomplete."

    def observation(self, sample):
        if self.measurement:
            raise RuntimeError("Independent recorder owns physical observations")
        self._put("observed_trace", sample.received, dict(
            phase=self.phase, segment_index=self.segment, _sample=sample))

    def packet(self, command, started, finished, sim=None):
        try:
            self._put("command_trace", started, dict(
                phase=self.phase, segment_index=self.segment,
                simulation_time_at_write_s=float(sim.data.time) if sim is not None else None,
                send_finished_s=finished - self.begin, latest_requested_source_s=self.source_time,
                **command_fields(command, self.slots, self.weight_slot)))
        except Exception as error:
            self.error = str(error)

    def _write(self):
        while True:
            item = self.pending.get()
            if item is None:
                return
            stream, elapsed, fields = item
            try:
                if stream == "observed_trace":
                    fields.update(fields.pop("_sample").trace_fields(self.begin))
                self.bundle.write(stream, elapsed, **fields)
                timing = self.timing.setdefault(stream, dict(first_s=elapsed, last_s=elapsed, max_gap_s=0.))
                timing["max_gap_s"] = max(timing["max_gap_s"], elapsed - timing["last_s"])
                timing["last_s"] = elapsed
            except Exception as error:
                self.error = str(error)


@contextmanager
def capture_replay(directory, *, urdf, contracts, sources, keys, body_keys, simulated, weight_slot,
                   event_log, metadata, measurement=None):
    """Archive original, unstretched plan frames and the settings used to execute them."""
    slots = [body_keys.index(key) for key in keys]
    if len(body_keys) != 29 or len(set(body_keys)) != 29 or len(set(slots)) != 14:
        raise ValueError("Invalid G1 capture joint orders.")
    info = dict(**metadata, backend="arm_sdk_rehearsal" if simulated else "g1_arm_sdk",
                sdk_revision=contracts[0]["replay_scope"]["sdk_revision"],
                command_joint_order=keys, source_joint_order=keys, observed_joint_order=body_keys,
                command_slots=slots, weight_slot=weight_slot, joint_position_unit="rad",
                velocity_unit="rad/s", torque_unit="Nm", quaternion_order="wxyz",
                command_elapsed_basis="host_transport_write_start",
                observation_elapsed_basis="host_feedback_receipt", event_log=event_log,
                urdf_sha256=contracts[0]["urdf_sha256"],
                limitations=["SDK writes do not confirm actuator application",
                             "No measured world translation, foot contact or stock controller state",
                             "URDF alone does not describe external assets, support or ground contacts"])
    if measurement:
        info.update(measurement.expected, observation_elapsed_basis="independent_host_callback_monotonic")
    if simulated:
        info["limitations"].append("SDK rehearsal fills arm slots only. Use qpos/qvel for simulated state.")
    with open_trace_bundle(directory, clock_id="host_monotonic", metadata=info) as bundle:
        model = directory / "robot.urdf"
        model.write_bytes(urdf.read_bytes())
        if digest(model) != info["urdf_sha256"]:
            raise ValueError("Captured URDF differs from the reviewed model.")
        (directory / "contracts.json").write_text(json.dumps(contracts, indent=2, allow_nan=False) + "\n")
        for index, (label, times, positions) in enumerate(sources):
            for timestamp, values in zip(times, positions, strict=True):
                bundle.write("source_input", None, source_clock_id="original_plan_elapsed",
                             segment_index=index, label=label, source_time_s=float(timestamp),
                             joint_positions=list(values))
        recorder = ReplayCapture(bundle, slots, weight_slot, measurement)
        try:
            with recorder.recording():
                yield recorder
        finally:
            bundle.manifest["sha256"] = {p.name: digest(p) for p in directory.iterdir()
                                         if p.is_file() and p.name != "trace_manifest.json"}
        if simulated and not (directory / "scene.mjb").is_file() and recorder.timing:
            raise RuntimeError("Rehearsal lacks a recorded MuJoCo scene.")
