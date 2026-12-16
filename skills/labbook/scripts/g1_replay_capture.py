"""Persist G1 replay measurements without doing file I/O on DDS or SDK threads."""
from contextlib import contextmanager
import hashlib
import json
from queue import Full, Queue
from threading import Thread
import time

from g1_replay_monitor import body_measurement
from trace_bundle import open_trace_bundle


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def save_scene(sim, directory):
    """Called on the simulation thread after reset, before the first physics step."""
    import numpy as np

    mj, model, data = sim.mj, sim.model, sim.data
    mj.mj_saveModel(model, str(directory / "scene.mjb"), None)
    spec = mj.mjtState.mjSTATE_INTEGRATION
    initial = np.empty(mj.mj_stateSize(model, spec))
    mj.mj_getState(model, data, initial, spec)
    scene = dict(mujoco=mj.__version__, timestep_s=float(model.opt.timestep),
                 gravity=model.opt.gravity.tolist(), integrator=int(model.opt.integrator),
                 substeps=int(sim.substeps), initial_time_s=float(data.time),
                 state_spec="mjSTATE_INTEGRATION", initial_state=initial.tolist(),
                 qpos=data.qpos.tolist(), qvel=data.qvel.tolist())
    (directory / "scene.json").write_text(json.dumps(scene, allow_nan=False) + "\n")


class ReplayCapture:
    """Copy mutable packet fields at the transport boundary. One writer owns the files."""

    def __init__(self, bundle, slots, weight_slot):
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

    def bind(self, begin, snapshot):
        self.begin, self.snapshot = begin, snapshot

    def _put(self, stream, stamp, fields):
        try:
            self.pending.put_nowait((stream, stamp - self.begin, fields))
        except Full:
            self.error = "Trace writer queue overflow. Capture is incomplete."

    def observation(self, state, imu, stamp, sim):
        try:
            fields = dict(phase=self.phase, segment_index=self.segment, fsm=self.snapshot(),
                          robot_tick=int(state.tick), mode_pr=int(state.mode_pr),
                          mode_machine=int(state.mode_machine), _state=state)
            for name in ("gyroscope", "accelerometer"):
                if hasattr(imu, name):
                    fields[name] = tuple(getattr(imu, name))
            if sim is not None:
                fields.update(simulation_time_s=float(sim.data.time),
                              qpos=sim.data.qpos.tolist(), qvel=sim.data.qvel.tolist())
            self._put("observed_trace", stamp, fields)
        except Exception as error:
            self.error = str(error)

    def packet(self, command, started, finished, sim=None):
        try:
            motors = [command.motor_cmd[i] for i in self.slots]
            self._put("command_trace", started, dict(
                phase=self.phase, segment_index=self.segment, mode="arm_sdk",
                simulation_time_at_write_s=float(sim.data.time) if sim is not None else None,
                send_finished_s=finished - self.begin, latest_requested_source_s=self.source_time,
                mode_pr=int(command.mode_pr), mode_machine=int(command.mode_machine),
                arm_weight=float(command.motor_cmd[self.weight_slot].q),
                joint_targets=[float(m.q) for m in motors],
                target_velocities_rad_s=[float(m.dq) for m in motors],
                feedforward_torques_nm=[float(m.tau) for m in motors],
                kp=[float(m.kp) for m in motors], kd=[float(m.kd) for m in motors]))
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
                    state = fields.pop("_state")
                    roll, pitch, yaw = state.imu_state.rpy
                    fields.update(pelvis_roll_rad=float(roll), pelvis_pitch_rad=float(pitch),
                                  pelvis_yaw_rad=float(yaw), **body_measurement(state))
                self.bundle.write(stream, elapsed, **fields)
                timing = self.timing.setdefault(stream, dict(first_s=elapsed, last_s=elapsed, max_gap_s=0.))
                timing["max_gap_s"] = max(timing["max_gap_s"], elapsed - timing["last_s"])
                timing["last_s"] = elapsed
            except Exception as error:
                self.error = str(error)


@contextmanager
def capture_replay(directory, *, urdf, contracts, sources, keys, body_keys, simulated, weight_slot,
                   event_log, metadata):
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
        recorder = ReplayCapture(bundle, slots, weight_slot)
        recorder.worker.start()
        try:
            yield recorder
        finally:
            # The runner has closed the SDK and handled any emergency before draining.
            recorder.pending.put(None)
            recorder.worker.join()
            bundle.manifest["host_timing"] = recorder.timing
            if recorder.error is not None:
                bundle.manifest["capture_error"] = recorder.error
            bundle.manifest["sha256"] = {p.name: digest(p) for p in directory.iterdir()
                                         if p.is_file() and p.name != "trace_manifest.json"}
        if simulated and not (directory / "scene.mjb").is_file() and recorder.timing:
            raise RuntimeError("Rehearsal lacks a recorded MuJoCo scene.")
        if recorder.error is not None:
            raise RuntimeError(f"Replay measurement failed: {recorder.error}")
