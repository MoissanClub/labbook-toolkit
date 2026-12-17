"""Canonical source, command and observation JSONL datasets for a labbook run."""

from contextlib import contextmanager, ExitStack
import hashlib
import json
import math
from pathlib import Path
import time

STREAMS = ("source_input", "command_trace", "observed_trace")


def host_clock_origin(begin):
    """Identify a common monotonic origin across processes on the same Linux boot."""
    now = time.monotonic()
    origin = dict(host_monotonic_origin_s=begin,
                  host_unix_origin_ns_estimate=time.time_ns() - round((now - begin) * 1e9))
    try:
        boot = Path("/proc/sys/kernel/random/boot_id").read_bytes().strip()
    except OSError:
        pass
    else:
        if boot:
            origin["boot_sha256"] = hashlib.sha256(boot).hexdigest()
    return origin


def save_mujoco_scene(mj, model, data, directory, substeps):
    """Called on the simulation thread after reset, before the first physics step."""
    import numpy as np

    mj.mj_saveModel(model, str(directory / "scene.mjb"), None)
    spec = mj.mjtState.mjSTATE_INTEGRATION
    initial = np.empty(mj.mj_stateSize(model, spec))
    mj.mj_getState(model, data, initial, spec)
    scene = dict(mujoco=mj.__version__, timestep_s=float(model.opt.timestep),
                 gravity=model.opt.gravity.tolist(), integrator=int(model.opt.integrator),
                 substeps=int(substeps), initial_time_s=float(data.time),
                 state_spec="mjSTATE_INTEGRATION", initial_state=initial.tolist(),
                 qpos=data.qpos.tolist(), qvel=data.qvel.tolist())
    (directory / "scene.json").write_text(json.dumps(scene, allow_nan=False) + "\n")


class TraceBundle:
    def __init__(self, streams, manifest=None):
        self.manifest = manifest
        self.streams = streams
        self.counts = dict.fromkeys(STREAMS, 0)

    def write(self, stream, elapsed_s, **fields):
        if elapsed_s is None:
            if stream != "source_input":
                raise ValueError("Only archived source inputs may omit run elapsed time.")
        elif not math.isfinite(elapsed_s) or elapsed_s < 0:
            raise ValueError("Trace elapsed time must be finite and nonnegative.")
        sequence = self.counts[stream]
        row = {**fields, "sequence": sequence, "elapsed_s": elapsed_s}
        self.streams[stream].write(json.dumps(row, allow_nan=False) + "\n")
        self.counts[stream] += 1
        return sequence

    def observe_mujoco(self, data, start_sim, **context):
        """Whole-model state at the current simulation clock, including uncommanded joints."""
        self.write("observed_trace", float(data.time) - start_sim, **context,
                   qpos=data.qpos.tolist(), qvel=data.qvel.tolist(), sensordata=data.sensordata.tolist())

    def replay_source(self, frames, *, clock_id):
        for timestamp, values in frames:
            self.write("source_input", None, source_clock_id=clock_id,
                       source_time_s=float(timestamp), joint_positions=list(values))


@contextmanager
def open_trace_bundle(path, *, clock_id, metadata):
    """Create a new bundle and preserve partial capture with an incomplete status."""
    path.mkdir()
    manifest = {
        **metadata, "schema_version": 1, "clock_id": clock_id,
        "time_unit": "s", "origin": "run_start", "status": "incomplete",
        "streams": {name: f"{name}.jsonl" for name in STREAMS},
    }
    manifest_path = path / "trace_manifest.json"

    def save_manifest():
        pending = path / ".trace_manifest.tmp"
        pending.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
        pending.replace(manifest_path)

    save_manifest()
    with ExitStack() as stack:
        streams = {
            name: stack.enter_context((path / filename).open("x", encoding="utf-8", buffering=1))
            for name, filename in manifest["streams"].items()
        }
        bundle = TraceBundle(streams, manifest)
        try:
            yield bundle
        except BaseException:
            manifest["sample_counts"] = bundle.counts
            save_manifest()
            raise
    manifest.update(status="closed", sample_counts=bundle.counts)
    save_manifest()
