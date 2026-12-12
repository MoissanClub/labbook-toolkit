import csv
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "skills" / "labbook" / "scripts"
sys.path.insert(0, str(SCRIPTS))
SPEC = importlib.util.spec_from_file_location("replay_unitree_g1", SCRIPTS / "replay_unitree_g1.py")
REPLAY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(REPLAY)


def write_combined_trace(path):
    fields = [
        "source_time_s",
        *(f"command:{key}" for key in REPLAY.ARM_KEYS),
        *(f"published_observed:{key}" for key in REPLAY.ARM_KEYS),
    ]
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for stamp, command, observed in ((3.0, 0.75, 0.0), (3.1, 1.25, 0.01)):
            row = {"source_time_s": stamp}
            row.update({f"command:{key}": command for key in REPLAY.ARM_KEYS})
            row.update({f"published_observed:{key}": observed for key in REPLAY.ARM_KEYS})
            writer.writerow(row)


def write_urdf(path):
    joints = []
    for key in REPLAY.ARM_KEYS:
        joints.append(
            f'<joint name="{REPLAY.model_name(key)}" type="revolute">'
            '<limit lower="-2" upper="2" effort="1" velocity="1"/>'
            "</joint>"
        )
    path.write_text(f"<robot name=\"g1-test\">{''.join(joints)}</robot>")


def test_combined_trace_uses_published_observations(tmp_path):
    trace = tmp_path / "trace.csv"
    write_combined_trace(trace)

    frames, initial = REPLAY.trace_data(trace)

    assert [frame[0] for frame in frames] == [3.0, 3.1]
    assert frames[0][1] == [0.0] * 14
    assert frames[1][1] == [0.01] * 14
    assert initial == [0.0] * 14


def test_prepare_records_observed_stream_provenance(tmp_path):
    trace = tmp_path / "trace.csv"
    urdf = tmp_path / "g1.urdf"
    output = tmp_path / "plan.json"
    write_combined_trace(trace)
    write_urdf(urdf)

    REPLAY.prepare(SimpleNamespace(trace=trace, label="observed", urdf=urdf, output=output))

    plan = REPLAY.json.loads(output.read_text())
    assert plan["version"] == 2
    assert plan["provenance"]["position_stream"] == "published_observed"
    assert plan["provenance"]["source_clock"] == "source_time_s"
    assert plan["provenance"]["observation_order"] == "before_corresponding_command"
    assert plan["provenance"]["joint_limit_projection"] == {
        "applied": False,
        "clipped_value_count": 0,
        "clipped_sample_count": 0,
        "maximum_abs_correction_rad": 0.0,
        "joints": [],
    }
    assert plan["segments"]["observed"][1]["action"] == {
        key: 0.01 for key in REPLAY.ARM_KEYS
    }


def test_legacy_plan_is_rejected(tmp_path):
    trace = tmp_path / "trace.csv"
    urdf = tmp_path / "g1.urdf"
    output = tmp_path / "plan.json"
    write_combined_trace(trace)
    write_urdf(urdf)
    REPLAY.prepare(SimpleNamespace(trace=trace, label="observed", urdf=urdf, output=output))
    plan = REPLAY.json.loads(output.read_text())
    plan["version"] = 1

    try:
        REPLAY.check_plan(plan, "observed", urdf)
    except ValueError as error:
        assert "version" in str(error)
    else:
        raise AssertionError("Legacy command-era plans must fail closed")


def test_prepare_records_joint_limit_projection(tmp_path):
    trace = tmp_path / "trace.csv"
    urdf = tmp_path / "g1.urdf"
    output = tmp_path / "plan.json"
    write_combined_trace(trace)
    write_urdf(urdf)
    with trace.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    rows[1][f"published_observed:{REPLAY.ARM_KEYS[0]}"] = "2.0001"
    with trace.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)

    REPLAY.prepare(SimpleNamespace(trace=trace, label="observed", urdf=urdf, output=output))

    plan = REPLAY.json.loads(output.read_text())
    projection = plan["provenance"]["joint_limit_projection"]
    assert projection["applied"] is True
    assert projection["clipped_value_count"] == 1
    assert projection["clipped_sample_count"] == 1
    assert projection["maximum_abs_correction_rad"] > 0
    assert projection["joints"] == [REPLAY.ARM_KEYS[0]]
    assert plan["segments"]["observed"][1]["action"][REPLAY.ARM_KEYS[0]] == 2.0


def test_zero_home_rejects_recorded_elbow_before_acquisition():
    import numpy as np
    import pytest
    from g1_replay_session import validate_home

    initial = np.zeros(14)
    initial[10] = 1.519
    cfg = SimpleNamespace(lower=[-2]*14, upper=[2]*14, max_displacement=0.05, max_velocity=0.1)
    with pytest.raises(ValueError, match="displacement"):
        validate_home(cfg, initial, initial)


def test_handoff_transport_counts_successful_active_packets_only(monkeypatch):
    import pytest
    import g1_replay_session as session

    now = 0.0
    monkeypatch.setattr(session.time, "monotonic", lambda: now)
    written = []
    def write(packet):
        written.append(packet.motor_cmd[29].q)

    backend = SimpleNamespace(write=write)
    transport = session.HandoffTransport(backend, 29)
    packet = SimpleNamespace(motor_cmd=[SimpleNamespace(q=0.0) for _ in range(30)])
    transport.fade_started = now
    for step in range(101):
        now = step * 0.02 + 0.001
        packet.motor_cmd[29].q = 1.0
        transport.write(packet)
        if step == 10:
            packet.motor_cmd[29].q = 0.0
            transport.write(packet)
            assert written[-1] == 0.0
            assert len(transport.weight_writes) == 11
    assert [weight for _, weight in transport.weight_writes] == [(100-i)/100 for i in range(101)]

    def fail(packet):
        raise OSError("write failed")
    backend.write = fail
    transport = session.HandoffTransport(backend, 29)
    transport.fade_started = now
    packet.motor_cmd[29].q = 1.0
    with pytest.raises(OSError):
        transport.write(packet)
    assert transport.weight_writes == []


def test_home_timeout_and_stop_precede_weight_transfer(monkeypatch):
    import numpy as np
    import pytest
    import g1_replay_session as session

    from threading import RLock
    now = 0.0
    def advance(seconds):
        nonlocal now
        now += seconds
    monkeypatch.setattr(session.time, "monotonic", lambda: now)
    monkeypatch.setattr(session.time, "sleep", advance)
    cfg = SimpleNamespace(period_s=0.05)
    robot = SimpleNamespace(lock=RLock(), transport=SimpleNamespace(fade_started=None))
    def send(phase, target):
        assert phase == "return_home" and np.all(target == 0)
        return np.full(14, 0.05), np.zeros(14)
    for poll, expected in ((lambda: "", RuntimeError), (lambda: "stop", session.EmergencyStop)):
        with pytest.raises(expected):
            session.controlled_release(robot, cfg, REPLAY.ARM_KEYS, send, poll, lambda *a, **k: None, lambda m: None)
        assert robot.transport.fade_started is None


def test_mode_change_at_enter_requires_fresh_confirmation(monkeypatch):
    from io import StringIO
    import numpy as np
    import pytest
    import g1_replay_session as session

    mode = (1, 0)
    prompts = []
    activated = []
    log = StringIO()
    # Each key models a change on the controller immediately before the keypress.
    inputs = iter([
        ((1, 0), ""),
        ((501, 1), "continue"),       # Enter in Damping cannot acquire.
        ((501, 0), ""),
        ((801, 0), "continue"),       # Mode changes at the acquisition prompt.
        (None, "continue"),           # Missing feedback cannot acquire.
        ((501, 0), ""),
        ((501, 0), "continue"),
    ])
    def poll():
        nonlocal mode
        mode, key = next(inputs)
        return key

    class ActivationReached(Exception):
        pass

    def activate():
        activated.append(mode)
        raise ActivationReached()

    zero = np.zeros(14)
    obs = {key: 0.0 for q in REPLAY.ARM_KEYS for key in (q, q.replace(".q", ".dq"))}
    robot = SimpleNamespace(connect=lambda: None, activate=activate, observation=lambda: obs,
                            writer=False, close=lambda: None, fault_context=None)
    cfg = SimpleNamespace(lower=zero-2, upper=zero+2, max_displacement=.05, max_velocity=.1)
    monkeypatch.setattr(session.time, "sleep", lambda seconds: None)
    with pytest.raises(ActivationReached):
        session.run(robot, cfg, REPLAY.ARM_KEYS, [0], [zero], zero, poll, log,
                    lambda: pytest.fail("unexpected Damping"), prompts.append, 1, "hold",
                    read_mode=lambda: mode)
    assert activated == [(501, 0)]
    assert sum("Press Enter to acquire" in prompt for prompt in prompts) == 2
    assert any("Use the controller" in prompt for prompt in prompts)
    assert any("Waiting for fresh" in prompt for prompt in prompts)
    assert any("stationary standing" in prompt for prompt in prompts)


def test_sport_mode_reader_expires_and_closes(monkeypatch):
    import pytest
    reader = pytest.importorskip("g1_replay_mode", exc_type=ImportError)
    from unittest.mock import Mock

    cfg = SimpleNamespace(domain_id=0, network_interface="test")
    factory, subscriber = Mock(), Mock()
    monkeypatch.setattr(reader, "ChannelFactoryInitialize", factory)
    monkeypatch.setattr(reader, "ChannelSubscriber", lambda topic, schema: subscriber)
    now = 42.0
    monkeypatch.setattr(reader.time, "monotonic", lambda: now)
    with reader.sport_mode_reader(cfg) as read:
        factory.assert_called_once_with(0, "test")
        assert read() is None
        receive, = subscriber.Init.call_args.args
        receive(reader.SportModeState_(501, 0, 0, 0.0))
        assert read() == (501, 0)
        now += .251
        assert read() is None
        receive(reader.SportModeState_(1, 0, 0, 0.0))
        assert read() == (1, 0)
    subscriber.Close.assert_called_once()


def test_read_only_mode_check_waits_then_exits(monkeypatch, capsys):
    from contextlib import nullcontext
    import pytest
    import g1_replay_session as session

    reader = pytest.importorskip("g1_replay_mode", exc_type=ImportError)
    modes = iter([(1, 0), (501, 1), (501, 0)])
    monkeypatch.setattr(reader, "sport_mode_reader", lambda cfg: nullcontext(lambda: next(modes)))
    monkeypatch.setattr(REPLAY, "keyboard", lambda: nullcontext(lambda: ""))
    monkeypatch.setattr(REPLAY, "speech_program", lambda: None)
    monkeypatch.setattr(session.time, "sleep", lambda seconds: None)
    REPLAY.check_mode(SimpleNamespace(network_interface="test", domain_id=0))
    output = capsys.readouterr().out
    assert output.index("Use the controller") < output.index("stationary standing") < output.index("PASS:")
