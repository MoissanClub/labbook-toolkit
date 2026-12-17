from pathlib import Path
from types import SimpleNamespace as Obj
import csv
import json
import subprocess
import sys
import threading
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/labbook/scripts"))
import g1_replay_monitor as monitor
from g1_replay_session import HandoffTransport, ModeLog
from g1_replay_capture import capture_replay, digest, save_scene
from replay_unitree_g1 import ARM_KEYS
from g1_trace_replay import persist
from export_g1_replay import export


def test_background_display_during_activation(monkeypatch):
    reported = threading.Event()
    def display(line, **_):
        if "activating" in line and "501/1" in line and "weight 1.0" in line:
            reported.set()
    monkeypatch.setattr(monitor, "print", display, raising=False)
    reader = monitor.SportModeReader(display=True)
    reader.start(time.monotonic())
    try:
        reader.phase("activating")
        reader.written(1., time.monotonic())
        reader.receive(Obj(fsm_id=501, fsm_mode=1))
        assert reported.wait(1.)  # no polling and no keypress
    finally:
        reader.close()
    assert not reader._worker.is_alive()


def test_transient_and_stale_edges_are_independent_of_gate(monkeypatch):
    now = 0.
    monkeypatch.setattr(time, "monotonic", lambda: now)
    events = []
    reader = monitor.SportModeReader()
    log = ModeLog(reader, 0., lambda name, **fields: events.append((name, fields)))
    reader.receive(Obj(fsm_id=501, fsm_mode=0))
    log.attach(Obj(transport=Obj()), lambda msg: None, ordered=True)
    assert log.check("acquisition") == (501, 0)
    log.update("activating")
    reader.written(1., now)
    for submode in (1, 1, 0):
        now += .01
        reader.receive(Obj(fsm_id=501, fsm_mode=submode))
    log.update("pre_replay")
    now += .251
    reader.receive(Obj(fsm_id=501, fsm_mode=0))
    assert log.check("before_playback") == (501, 0)
    alerts = [e for name, e in events if name == "locomotion_mode_alert"]
    assert [e["action"] for e in alerts] == ["warning", "cleared", "warning", "cleared"]
    assert alerts[0]["phase"] == "activating" and alerts[0]["fsm"]["received_host_s"] == .01
    assert alerts[2]["fsm"]["status"] == "stale" and alerts[2]["phase"] == "pre_replay"


def test_capture_scene_roundtrip(tmp_path):
    mj = pytest.importorskip("mujoco")
    model = mj.MjModel.from_xml_string('<mujoco><worldbody><body><joint/><geom size=".1"/></body></worldbody></mujoco>')
    data = mj.MjData(model)
    data.qpos[0] = .42
    save_scene(Obj(mj=mj, model=model, data=data, substeps=2), tmp_path)
    restored = mj.MjModel.from_binary_path(str(tmp_path / "scene.mjb"))
    state = json.loads((tmp_path / "scene.json").read_text())
    import numpy as np
    data2 = mj.MjData(restored)
    mj.mj_setState(restored, data2, np.array(state["initial_state"]), mj.mjtState.mjSTATE_INTEGRATION)
    assert data2.qpos[0] == .42


def test_transport_capture_and_mujoco_export(tmp_path, monkeypatch):
    now = 1.
    monkeypatch.setattr(time, "monotonic", lambda: now)
    urdf = tmp_path / "input.urdf"
    urdf.write_text("<robot/>")
    keys = [f"leg{i}" for i in range(15)] + list(ARM_KEYS)
    contract = dict(urdf_sha256=digest(urdf), replay_scope=dict(sdk_revision="test"))
    directory = tmp_path / "test.traces"
    entries = []
    reader = monitor.SportModeReader()
    reader.receive(Obj(fsm_id=501, fsm_mode=0))
    log = ModeLog(reader, now, lambda name, **fields: entries.append((name, fields)))
    callbacks = []
    transport = HandoffTransport(Obj(connect=lambda cfg, cb: callbacks.append(cb),
                                     write=lambda pkt: None, wait_ready=lambda pkt: None), 29)
    with capture_replay(directory, urdf=urdf, contracts=[contract], sources=[("a", [0.], [[0.]*14])],
                        keys=ARM_KEYS, body_keys=keys, simulated=False, weight_slot=29,
                        event_log="test.jsonl", metadata={}) as capture:
        transport.capture = capture
        log.attach(Obj(transport=transport), lambda msg: None)
        transport.connect(None, lambda state: None)
        state = Obj(mode_pr=0, mode_machine=5, tick=11,
                    motor_state=[Obj(q=i*.001, dq=0., tau_est=2.) for i in range(29)],
                    imu_state=Obj(quaternion=[1.,0.,0.,0.], rpy=[.03,0.,0.], gyroscope=[1.,2.,3.]))
        pkt = Obj(mode_pr=0, mode_machine=5,
                  motor_cmd=[Obj(q=0., dq=0., tau=.05, kp=5., kd=.5) for _ in range(30)])
        callbacks[0](state)
        transport.wait_ready(pkt)
        log.update("replay")
        pkt.motor_cmd[29].q = 1.
        for i in range(3):
            now += .01
            pkt.motor_cmd[15].q = .1 * i
            transport.write(pkt)
        now += .01
        state.tick = 13
        state.motor_state[15].q += .04
        callbacks[0](state)
        reader.receive(Obj(fsm_id=501, fsm_mode=1))
        log.update()
    manifest = json.loads((directory / "trace_manifest.json").read_text())
    assert manifest["sample_counts"] == dict(source_input=1, command_trace=4, observed_trace=2)
    alert, = [r for e, r in entries if e == "locomotion_mode_alert"]
    assert alert["robot_tick"] == 13 and len(alert["body_measured_rad"]) == 29
    packets = [json.loads(line) for line in (directory / "command_trace.jsonl").read_text().splitlines()]
    assert packets[0]["arm_weight"] == 0. and packets[1]["kp"] == [5.]*14
    assert packets[1]["feedforward_torques_nm"] == [.05]*14
    event_file = tmp_path / "test.jsonl"
    event_file.write_text("{}\n")
    persist(event_file, tmp_path / "archive")
    copy = tmp_path / "archive" / "test.traces"
    out = tmp_path / "aligned"
    with pytest.raises(ValueError, match="Feedback gap"):
        export(copy, out, 0, .02)
    result = export(copy, out, 0, .05)
    assert result["initial_observation"]["gyroscope"] == [1., 2., 3.]
    assert result["initial_observation"]["body_measured_rad"][15] == .015
    for name, values in [("commands", [0., .1, .2]), ("observed", [.025, .035, .045])]:
        with (out / (name+".csv")).open() as stream:
            assert [float(r[ARM_KEYS[0]]) for r in csv.DictReader(stream)] == pytest.approx(values)
    # New paired capture has a separate receipt clock origin and no local observation rows.
    independent = tmp_path / "passive"
    independent.mkdir()
    body = independent / "observed_trace.jsonl"
    body.write_text("".join(json.dumps(dict(r, elapsed_s=r["elapsed_s"] + 2.)) + "\n"
                            for r in map(json.loads, (copy/"observed_trace.jsonl").read_text().splitlines())))
    (copy/"observed_trace.jsonl").write_bytes(b"")
    manifest.update(measurement_id="paired", boot_sha256="boot", network_interface="mock",
                    domain_id=0, robot_serial="test")
    manifest["sha256"]["observed_trace.jsonl"] = digest(copy/"observed_trace.jsonl")
    manifest["sample_counts"]["observed_trace"] = 0
    (copy/"trace_manifest.json").write_text(json.dumps(manifest))
    passive = dict(manifest, backend="g1_passive_dds", measurement_interruptions=0, duration_s=3.,
                   summary={"body": {"status": "received"}, "fsm": {"status": "received"}},
                   host_monotonic_origin_s=manifest["host_monotonic_origin_s"] - 2.,
                   sha256={body.name: digest(body)})
    (independent/"trace_manifest.json").write_text(json.dumps(passive))
    with pytest.raises(ValueError, match="--measurement"):
        export(copy, tmp_path/"missing", 0, .05)
    export(copy, tmp_path/"paired", 0, .05, independent)
    with (tmp_path/"paired"/"observed.csv").open() as stream:
        assert [float(r[ARM_KEYS[0]]) for r in csv.DictReader(stream)] == pytest.approx([.025,.035,.045])
    passive["measurement_id"] = "unrelated"
    (independent/"trace_manifest.json").write_text(json.dumps(passive))
    with pytest.raises(ValueError, match="mismatched"):
        export(copy, tmp_path/"wrong", 0, .05, independent)
    (copy / "command_trace.jsonl").write_text("{}")
    with pytest.raises(ValueError, match="checksum"):
        export(copy, tmp_path/"corrupt", 0, .05)

    pytest.importorskip("mujoco")
    scene = tmp_path / "test.xml"
    bodies = ''.join(f'<body pos="{i} 0 0"><joint name="{k}"/><geom size=".1"/></body>' for i, k in enumerate(ARM_KEYS))
    actuators = ''.join(f'<position joint="{k}" kp="5"/>' for k in ARM_KEYS)
    scene.write_text(f'<mujoco><worldbody>{bodies}</worldbody><actuator>{actuators}</actuator></mujoco>')
    subprocess.run([sys.executable, str(Path(monitor.__file__).with_name("replay_joint_positions.py")),
                    "--model", str(scene), "--trace", str(out/"commands.csv"), "--reference", str(out/"observed.csv"),
                    "--no-transitions", "--trace-dir", str(out/"sim.traces"), "--report", str(out/"report.json")], check=True)
    assert (out/"report.json").is_file()


def test_fault_drains_writer_and_keeps_partial_capture(tmp_path):
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot/>")
    folder = tmp_path / "fault.traces"
    contract = dict(urdf_sha256=digest(urdf), replay_scope=dict(sdk_revision="test"))
    with pytest.raises(RuntimeError, match="control fault"):
        with capture_replay(folder, urdf=urdf, contracts=[contract], sources=[], keys=ARM_KEYS,
                            body_keys=[str(i) for i in range(15)]+list(ARM_KEYS), simulated=False,
                            weight_slot=29, event_log="fault.jsonl", metadata={}) as recorder:
            recorder.bind(0.)
            recorder._put("command_trace", .01, {"arm_weight": 0.})
            recorder._put("command_trace", .02, {"arm_weight": float("nan")})
            raise RuntimeError("control fault")
    manifest = json.loads((folder/"trace_manifest.json").read_text())
    assert manifest["status"] == "incomplete" and manifest["capture_error"]
    assert manifest["sample_counts"]["command_trace"] == 1
    assert not recorder.worker.is_alive()
    with pytest.raises(ValueError, match="closed physical"):
        export(folder, tmp_path/"export", 0, .05)
