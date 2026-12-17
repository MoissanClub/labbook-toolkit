"""Regression checks for common targets and full-state simulation capture."""

import io
import json
from pathlib import Path
import sys

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "skills" / "labbook" / "scripts"
sys.path.insert(0, str(SCRIPTS))
from replay_core import ReplayTrajectory
from replay_joint_positions import full_state_capture, replay


def test_source_time_stretch_and_interpolation():
    trajectory = ReplayTrajectory([(10.0, (0.0,)), (10.125, (1.0,)), (10.25, (0.5,))], stretch=4)
    assert trajectory.times == (0.0, 0.5, 1.0)
    assert trajectory.target_at(0.25) == (0.5,)
    assert trajectory.target_at(0.25, interpolate=False) == (0.0,)
    assert trajectory.target_at(1.0) == (0.5,)
    assert trajectory.source_elapsed(0.75) == 0.1875


def test_mujoco_uses_shared_targets_and_captures_uncommanded_joint():
    mj = pytest.importorskip("mujoco")
    model = mj.MjModel.from_xml_string(
        '<mujoco><option timestep=".002" gravity="0 0 0" integrator="implicitfast"/>'
        '<worldbody><body><joint name="arm" armature=".1"/><geom type="sphere" size=".05"/>'
        '</body><body pos="1 0 0"><joint name="leg" armature=".1"/>'
        '<geom type="sphere" size=".05"/></body></worldbody>'
        '<actuator><position joint="arm" kp="20" kv="2"/></actuator></mujoco>'
    )
    data = mj.MjData(model)
    data.qpos[1] = 0.2
    mj.mj_forward(model, data)
    stream = io.StringIO()
    capture = full_state_capture(stream, model, data, ["arm"])
    frames = [(0.0, (0.0,)), (0.01, (0.2,)), (0.02, (0.4,))]
    trajectory = ReplayTrajectory(frames, stretch=2)
    rows = replay(mj, model, data, [0], frames, [(0, 1)], stretch=2, control_period=.008, capture=capture)
    header, *samples = map(json.loads, stream.getvalue().splitlines())
    assert [j["name"] for j in header["joints"]] == ["arm", "leg"]
    assert header["command_joint_order"] == ["arm"]
    assert [row[1] for row in rows] == list(trajectory.times)
    assert samples[1]["sim_time_s"] == pytest.approx(.02)
    assert samples[1]["applied_target"] == pytest.approx(trajectory.target_at(.016))
    assert all(len(raw["qpos"]) == len(raw["qvel"]) == 2 for raw in samples)
    assert all(raw["qpos"][1] == pytest.approx(.2) for raw in samples)
    assert data.ctrl[0] == pytest.approx(.4)


def test_mujoco_cli_writes_three_traces_with_common_clock(tmp_path, monkeypatch):
    pytest.importorskip("mujoco")
    from replay_joint_positions import main

    scene = tmp_path / "test.xml"
    scene.write_text(
        '<mujoco><worldbody><body><joint name="arm"/><geom size=".05"/></body>'
        '<body pos="1 0 0"><joint name="leg"/><geom size=".05"/></body></worldbody>'
        '<actuator><position joint="arm" kp="20"/></actuator></mujoco>'
    )
    source = tmp_path / "input.csv"
    source.write_text("time_s,arm\n10.0,0.0\n10.02,0.02\n")
    bundle = tmp_path / "run.traces"
    monkeypatch.setattr(sys, "argv", [
        "replay_joint_positions.py", "--model", str(scene), "--trace", str(source),
        "--trace-dir", str(bundle), "--no-transitions", "--control-period", ".005",
    ])
    main()
    manifest = json.loads((bundle / "trace_manifest.json").read_text())
    assert manifest["clock_id"] == "simulation"
    assert (bundle/"scene.mjb").stat().st_size > 0
    assert json.loads((bundle/"scene.json").read_text())["state_spec"] == "mjSTATE_INTEGRATION"
    assert manifest["command_joint_order"] == ["arm"]
    assert [joint["name"] for joint in manifest["observed_joint_layout"]] == ["arm", "leg"]

    def read(stream):
        return [json.loads(row) for row in (bundle / manifest["streams"][stream]).read_text().splitlines()]

    first = read("source_input")[0]
    assert first["source_time_s"] == 10.0
    assert first["elapsed_s"] is None
    assert [row["elapsed_s"] for row in read("command_trace")] == pytest.approx([0, .005, .01, .015, .02])
    samples = read("observed_trace")
    assert [sample["elapsed_s"] for sample in samples] == pytest.approx([0, .02])
    assert all(len(sample["qpos"]) == len(sample["qvel"]) == 2 for sample in samples)
