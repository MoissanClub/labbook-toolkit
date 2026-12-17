"""Synthetic DDS and local files only. No hardware or motion."""
import hashlib
import json
from pathlib import Path
import select
import sys
import time
from types import SimpleNamespace as Obj

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/labbook/scripts"))
import g1_measurement_gate as gate
import g1_telemetry as telemetry
from g1_replay_capture import ReplayCapture
from g1_replay_session import ModeLog
from trace_bundle import open_trace_bundle


def assets(root):
    (root / "robot.urdf").write_bytes(b"test")
    (root / "context.json").write_text(json.dumps(dict(robot_serial="fake", setup="mock",
        receiver_evidence="test only", simulation_assets_or_gaps="synthetic")))
    return {n: root / n for n in ("robot.urdf", "context.json")}


CFG = Obj(network_interface="mock", domain_id=3)
CONTRACT = dict(robot_serial="fake", urdf_sha256=hashlib.sha256(b"test").hexdigest())


def test_required(monkeypatch, tmp_path):
    monkeypatch.delenv("LABBOOK_MEASUREMENT", raising=False)
    with pytest.raises(gate.MeasurementUnavailable):
        gate.PairedMeasurement(CFG, CONTRACT)
    with pytest.raises(ValueError, match="paired"):
        telemetry.record(tmp_path/"test", "mock", paired=True)


def test_only_live_persisted_packets_unlock_controller(monkeypatch, tmp_path):
    path = tmp_path / "passive"
    monkeypatch.setenv("LABBOOK_MEASUREMENT", str(path))
    monkeypatch.setattr(gate, "boot_id", lambda: "test")
    callbacks = {}
    def factory(*args):
        return lambda k: Obj(Init=lambda cb: callbacks.update({k: cb}), Close=lambda: None)
    monkeypatch.setattr(telemetry, "sdk", factory)
    monkeypatch.setattr(telemetry.sys, "stdin", Obj(readline=lambda: "\n"))
    def feed(*args):
        imu = Obj(rpy=[0.]*3, quaternion=[1.,0.,0.,0.], gyroscope=[0.]*3, accelerometer=[0.]*3)
        state = Obj(motor_state=[Obj(q=.1, dq=0., tau_est=0.)]*35, imu_state=imu,
                    tick=1, mode_pr=0, mode_machine=5)
        for i in range(2):
            callbacks["fsm"](Obj(fsm_id=501, fsm_mode=i, task_id=i, task_time=0.))
            callbacks["body"](state)
        with pytest.raises(gate.MeasurementUnavailable):
            gate.PairedMeasurement(CFG, CONTRACT)
        state.tick = 2
        callbacks["body"](state)
        for _ in range(100):
            if (path/gate.STATUS).exists():
                break
            time.sleep(.001)
        pairing = gate.PairedMeasurement(CFG, CONTRACT)
        assert pairing.check()
        with pytest.raises(gate.MeasurementUnavailable, match="fresh writable"):
            gate.PairedMeasurement(CFG, CONTRACT)
        for wrong in (dict(domain_id=0), dict(network_interface="other")):
            with pytest.raises(gate.MeasurementUnavailable):
                gate.PairedMeasurement(Obj(**(vars(CFG) | wrong)), CONTRACT)
        for key in ("robot_serial", "urdf_sha256"):
            with pytest.raises(gate.MeasurementUnavailable):
                gate.PairedMeasurement(CFG, dict(CONTRACT, **{key: "wrong"}))
        return [True], [], []
    monkeypatch.setattr(select, "select", feed)
    result = telemetry.record(path, "mock", 3, None, factory=factory, assets=assets(tmp_path), paired=True)
    assert result["sample_counts"]["observed_trace"] == 3
    assert result["summary"]["fsm"]["details"]["transitions"] == 1
    with pytest.raises(gate.MeasurementUnavailable, match="stopped"):
        gate.PairedMeasurement(CFG, CONTRACT)


@pytest.mark.parametrize("change", [{"stamp": 5}, {"stamp": 11}, {"boot_sha256": "other"},
                                   {"measurement_id": "other"}, {"interruptions": 1}])
def test_loss_blocks_activation_and_marks_run_incomplete(tmp_path, monkeypatch, change):
    monkeypatch.setenv("LABBOOK_MEASUREMENT", str(tmp_path))
    monkeypatch.setattr(gate, "boot_id", lambda: "fakeboot")
    monkeypatch.setattr(gate.time, "monotonic", lambda: 10.)
    assets(tmp_path)
    writer = gate.MeasurementPublisher(tmp_path, vars(CFG).copy())
    status = tmp_path/gate.STATUS
    data = dict(writer.identity, stamp=10., interruptions=0)
    status.write_text(json.dumps(data))
    pairing = gate.PairedMeasurement(CFG, CONTRACT)
    out = tmp_path/"controller"
    with pytest.raises(gate.MeasurementUnavailable):
        with open_trace_bundle(out, clock_id="host_monotonic", metadata={}) as bundle:
            capture = ReplayCapture(bundle, [], 29, pairing)
            log = ModeLog(None, 10., lambda *args: None)
            log.capture = capture
            with capture.recording():
                log.before_activation()
                status.write_text(json.dumps({**data, **change}))
                log.before_activation()
    writer.close()
    info = json.loads((out/"trace_manifest.json").read_text())
    assert info["measurement_error"] and info["status"] == "incomplete"


def test_paired_controller_reads_for_control_without_recording_sensors():
    from threading import RLock
    from g1_measurement import sample_feedback

    events = []
    log = ModeLog(None, 0., lambda name, **fields: events.append((name, fields)))
    log.capture = Obj(measurement=object())
    transport = Obj(capture=log.capture, last_active_weight=1.)
    robot = Obj(lock=RLock(), transport=transport, tick=23, state_at=.123, state=object(),
                observation=lambda: {"arm.q": .1, "arm.dq": -.2})
    q, dq, context = sample_feedback(robot, ["arm.q"], ["arm.dq"], 0.)
    assert q[0] == .1 and dq[0] == -.2
    log.target("replay", .1, .122, q, context)
    name, row = events[0]
    assert name == "control_target" and row["robot_tick"] == 23
    assert row["target"] == [.1] and row["host_state_received_s"] == .123
    assert not {"fsm", "measured", "body_measured_rad", "measured_torque"} & row.keys()
