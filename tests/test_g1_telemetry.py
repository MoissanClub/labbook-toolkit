"""Synthetic hardware boundary and file lifecycle. No DDS domain or publisher."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace as Obj

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/labbook/scripts"))
import g1_telemetry as g1


def test_passive_inventory(tmp_path, monkeypatch):
    now = [10.]
    monkeypatch.setattr(g1.time, "monotonic", lambda: now[0])
    handlers = {}
    closed = []
    def factory(interface, domain):
        assert interface == "mock" and domain == 0
        def sub(key):
            if key == "odom_lf":
                raise ImportError("unsupported")
            return Obj(Init=lambda callback: handlers.update({key: callback}),
                       Close=lambda: closed.append(key))
        return sub

    def feed(seconds):
        imu = Obj(rpy=[0.]*3, quaternion=[1., 0., 0., 0.], gyroscope=[1.]*3,
                  accelerometer=[2.]*3, temperature=30)
        motor = Obj(q=.2, dq=.3, tau_est=.4, ddq=.5, temperature=[31, 32],
                    vol=48., sensor=[1, 2], mode=1, motorstate=0, reserve=[0]*4)
        cmd = Obj(mode=1, q=.2, dq=.3, kp=0., kd=0., tau=0., reserve=0)
        for i in range(11):
            now[0] = 10. + i/10
            handlers["fsm"](Obj(fsm_id=501, fsm_mode=int(i == 1), task_id=i, task_time=.1))
            if i % 2 == 0:
                handlers["body"](Obj(motor_state=[motor]*35, imu_state=imu, tick=i,
                                      mode_pr=0, mode_machine=5))
            handlers["torso"](imu)
            handlers["lowcmd"](Obj(motor_cmd=[cmd]*35, crc=1, mode_pr=0,
                                   mode_machine=5, reserve=[0]*4))
            handlers["odom"](Obj(position=[.1]*3, velocity=[0.]*3, yaw_speed=.1, error_code=0,
                                 stamp=Obj(sec=1, nanosec=i), imu_state=imu))
            imu.gyroscope[0] = cmd.q = motor.temperature[0] = 9

    root = tmp_path / "data"
    result = g1.record(root, "mock", seconds=1, factory=factory, wait=feed)
    assert set(closed) == set(handlers)
    assert result["status"] == "closed" and result["outcome"] == "coverage_passed"
    assert result["summary"]["odom_lf"]["status"] == "subscription_error"
    assert result["summary"]["body"]["hz"] == 5
    assert result["summary"]["fsm"]["hz"] == 10
    assert result["summary"]["fsm"]["details"]["transitions"] == 2
    assert result["summary"]["lowcmd"]["details"]["leg_kp_nonzero"] == 0
    assert result["sample_counts"]["command_trace"] == 0
    assert result["sample_counts"]["source_input"] == 0
    def rows(suffix):
        return list(map(json.loads, (root / f"observed_trace{suffix}.jsonl").read_text().splitlines()))
    assert rows("")[0]["body_motor"]["temperature"] == [[31, 32]] * 29
    assert rows("")[0]["pelvis_imu_temperature"] == 30
    assert rows(".torso")[0]["gyroscope"][0] == 1
    assert rows(".lowcmd")[0]["motor_cmd"]["q"] == [.2]*35
    assert rows(".odom")[-1]["stamp_nanosec"] == 10
    assert rows(".fsm")[1]["fsm_mode"] == 1
    assert all(s["fsm"]["pair"] == [501, 0] for s in rows(""))


@pytest.mark.parametrize("case", ["factory", "callback", "writer", "interrupt", "overflow"])
def test_failures_stay_incomplete(tmp_path, case, monkeypatch):
    handlers = {}
    def factory(interface, domain):
        if case == "factory":
            raise RuntimeError("no interface")
        return lambda key: Obj(Init=lambda cb: handlers.update({key: cb}), Close=lambda: None)
    def feed(seconds):
        if case == "interrupt":
            raise KeyboardInterrupt()
        if case == "overflow":
            def full(*args):
                raise g1.Full
            monkeypatch.setattr(g1.Queue, "put_nowait", full)
        if case == "callback":
            handlers["body"](Obj())
        else:
            handlers["fsm"](Obj(fsm_id=501, fsm_mode=1, task_id=1, task_time=float("nan")))
    with pytest.raises((RuntimeError, KeyboardInterrupt)):
        g1.record(tmp_path/"data", "mock", factory=factory, wait=feed)
    info = json.loads((tmp_path/"data"/"trace_manifest.json").read_text())
    assert info["status"] == "incomplete" and info["failure"]
    assert "outcome" not in info


def test_no_packets(tmp_path):
    factory = lambda *args: lambda key: Obj(Init=lambda cb: None, Close=lambda: None)
    result = g1.record(tmp_path/"data", "mock", factory=factory, wait=lambda _: None)
    assert result["outcome"] == "failed_baseline"
    assert all(s["status"] == "silent" for s in result["summary"].values())


def test_clock_and_placeholder_checks():
    metric = g1.Quality()
    for i in range(3):
        metric.update("odom", i*.1, dict(position=[0.]*3, velocity=[0.]*3, error_code=0,
                                          stamp_sec=0, stamp_nanosec=0))
    assert metric.report("odom", .3)["status"] == "inconclusive_odometry"
    with pytest.raises(ValueError):
        metric.update("odom", .05, {})
    metric = g1.Quality()
    for i in range(2):
        metric.update("fsm", i*.1, dict(fsm_id=501, fsm_mode=0))
    assert metric.report("fsm", .5)["status"] == "stale"


def test_sdk_packet_roundtrip_without_network(tmp_path, monkeypatch):
    sdk = pytest.importorskip("unitree_sdk2py.idl.default", exc_type=ImportError)
    import unitree_sdk2py.core.channel as channel
    from g1_replay_mode import SportModeState_
    subscriptions = {}
    monkeypatch.setattr(channel, "ChannelFactoryInitialize", lambda *args: None)

    def subscribe(topic, binding):
        def init(callback):
            subscriptions[topic] = lambda msg: callback(binding.deserialize(msg.serialize()))
        return Obj(Init=init, Close=lambda: None)

    monkeypatch.setattr(channel, "ChannelSubscriber", subscribe)

    def feed(seconds):
        for i in range(2):
            body = sdk.unitree_hg_msg_dds__LowState_()
            body.tick = i
            body.imu_state.quaternion[0] = 1.
            for m in body.motor_state:
                m.q = .1
            odom = sdk.unitree_go_msg_dds__SportModeState_()
            odom.position[0] = .5
            odom.stamp.sec = i
            subscriptions["rt/sportmodestate"](SportModeState_(501, 0, 1, .1))
            subscriptions["rt/lowstate"](body)
            subscriptions["rt/secondary_imu"](body.imu_state)
            subscriptions["rt/lowcmd"](sdk.unitree_hg_msg_dds__LowCmd_())
            subscriptions["rt/odommodestate"](odom)

    result = g1.record(tmp_path/"data", "mock", wait=feed)
    assert result["outcome"] == "coverage_passed"
    assert result["summary"]["body"]["details"]["sensor_complete"] == 2


def test_missing_extra_fields_and_short_window():
    metric = g1.Quality()
    for tick in range(3):
        metric.update("body", tick*.1, dict(
            robot_tick=tick, body_measured_rad=[.1]*29, body_measured_velocity_rad_s=[0.]*29,
            body_estimated_torque_nm=[0.]*29, fsm=dict(status="fresh"), pelvis_roll_rad=0.,
            pelvis_pitch_rad=0., pelvis_yaw_rad=0., pelvis_quaternion_wxyz=[1., 0., 0., 0.],
            gyroscope=[0.]*3, accelerometer=[0.]*3))
    assert metric.report("body", .3)["status"] == "missing_motor_fields"
    metric = g1.Quality()
    for i in range(2):
        metric.update("lowcmd", .1*i, dict(motor_cmd={k: [0.]*35 for k in ("q","dq","kp","kd","tau")}))
    assert metric.report("lowcmd", 10.)["status"] == "short_coverage"
