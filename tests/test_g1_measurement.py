"""Offline checks of the common observation and transport boundary."""
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as Obj

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/labbook/scripts"))
from g1_measurement import G1Measurement, sample_feedback
from g1_replay_capture import ReplayCapture
from g1_replay_monitor import SportModeReader
from g1_replay_session import HandoffTransport, ModeLog
from g1_trace_replay import replay_engines
from trace_bundle import open_trace_bundle


def packet(tick=10):
    return Obj(tick=tick, mode_machine=5, mode_pr=0,
               motor_state=[Obj(q=i*.01, dq=-i, tau_est=2*i) for i in range(35)],
               imu_state=Obj(rpy=[.1, .2, .3], quaternion=[1., 0., 0., 0.],
                             gyroscope=[1., 2., 3.], accelerometer=[4., 5., 6.]))


def test_monitor_controller_and_writer_share_observation(monkeypatch, tmp_path):
    import numpy as np

    now = 40.
    monkeypatch.setattr(time, "monotonic", lambda: now)
    reader = SportModeReader()
    reader.receive(Obj(fsm_id=501, fsm_mode=0))
    events, callbacks = [], []
    log = ModeLog(reader, now, lambda event, **fields: events.append((event, fields)))
    transport = HandoffTransport(Obj(connect=lambda cfg, cb: callbacks.append(cb)),
                                 29, compact_feedback=True)
    robot = Obj(transport=transport, lock=threading.RLock(), previous=np.zeros(1))
    robot.observation = lambda: {"a.q": robot.state.motor_state[15].q, "a.dq": -15., "a.tau": 30.}

    def delivered(sample):
        robot.state = sample
        robot.tick = sample.tick
        robot.state_at = now

    directory = tmp_path / "measured"
    with open_trace_bundle(directory, clock_id="host_monotonic", metadata={}) as bundle:
        recorder = transport.capture = ReplayCapture(bundle, (), 29)
        log.attach(robot, lambda message: None)
        transport.connect(None, delivered)
        receive, = callbacks
        now += .125
        raw = packet()
        receive(raw)
        assert robot.state is reader._feedback
        first = robot.state
        # Mutate every input before the recorder even starts.
        raw.motor_state[15].q = 99.
        raw.imu_state.rpy[2] = raw.imu_state.gyroscope[0] = raw.imu_state.accelerometer[0] = -9.
        now += .01
        reader.receive(Obj(fsm_id=501, fsm_mode=1))
        _, _, control = sample_feedback(robot, ["a.q"], ["a.dq"], 40.)
        log.update()
        now += .3
        receive(raw)  # repeated robot tick, new host observation, expired mode
        assert robot.state.observation_id == first.observation_id + 1
        with recorder.recording():
            pass
    before, after = map(json.loads, (directory / "observed_trace.jsonl").read_text().splitlines())
    changed, = [f for e, f in events if e == "locomotion_mode_change" and f["fsm"]["pair"] == (501, 1)]
    for key, value in first.fields(40.).items():
        assert before[key] == control[key] == changed[key] == value
    assert before["elapsed_s"] == before["host_state_received_s"] == .125
    assert before["body_measured_rad"][15] == .15
    assert len(before["body_measured_rad"]) == 29
    assert before["pelvis_yaw_rad"] == .3
    assert before["gyroscope"] == [1., 2., 3.]
    assert before["accelerometer"] == [4., 5., 6.]
    assert before["fsm"]["pair"] == [501, 0] and before["fsm"]["age_s"] == .125
    assert after["fsm"]["pair"] == [501, 1] and after["fsm"]["status"] == "stale"
    assert after["robot_tick"] == before["robot_tick"] and after["observation_id"] == 1


def test_simulation_and_physical_share_fields_without_fabricated_imu():
    msg = packet()
    del msg.imu_state.gyroscope
    msg.imu_state.accelerometer = None
    data = Obj(time=.004, qpos=[.1, .2], qvel=[.3, .4])
    sim = G1Measurement(0., lambda: (501, 0)).receive(msg, Obj(data=data))
    data.qpos[0] = -5.
    data.qvel[0] = -2.
    state = sim.trace_fields(0.)
    physical = G1Measurement(0.).receive(msg).trace_fields(0.)
    for key in physical.keys() - {"host_state_received_s", "fsm"}:
        assert physical[key] == state[key]
    assert "gyroscope" not in state and "accelerometer" not in state
    assert state["qpos"] == (.1, .2) and state["qvel"] == (.3, .4)
    assert state["simulation_time_s"] == .004 and "simulation_time_s" not in physical
    assert state["fsm"]["status"] == "synthetic"
    assert physical["fsm"]["status"] == "missing"


def test_legacy_callback_preserves_sdk_type_and_owned_measurement():
    msg = packet()
    reader = SportModeReader()
    transport = HandoffTransport(Obj(connect=lambda cfg, cb: cb(msg)), 29)
    transport.monitor = reader
    received = []
    transport.connect(None, received.append)
    assert received[0] is msg
    msg.motor_state[0].q = 1.
    assert reader._feedback.motor_state[0].q == 0.


def test_measurement_in_rehearsal_fingerprint():
    assert len(replay_engines({"runner_sha256": {}})["g1_measurement.py"]) == 64
