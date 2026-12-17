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
        session.run(robot, cfg, REPLAY.ARM_KEYS, [0], [zero], poll, log,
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
    import g1_replay_monitor as monitor
    from unittest.mock import Mock

    cfg = SimpleNamespace(domain_id=0, network_interface="test")
    factory, subscriber = Mock(), Mock()
    monkeypatch.setattr(reader, "ChannelFactoryInitialize", factory)
    monkeypatch.setattr(reader, "ChannelSubscriber", lambda topic, schema: subscriber)
    now = 42.0
    monkeypatch.setattr(monitor.time, "monotonic", lambda: now)
    monkeypatch.setattr(monitor.time, "time_ns", lambda: 1797363851110096378)
    with reader.sport_mode_reader(cfg) as read:
        factory.assert_called_once_with(0, "test")
        assert read() is None
        missing = read.snapshot(40.)
        assert missing["status"] == "missing"
        assert all(missing[k] is None for k in ("pair", "received_host_s", "received_unix_ns", "age_s"))
        receive, = subscriber.Init.call_args.args
        receive(reader.SportModeState_(501, 0, 0, 0.0))
        assert read() == (501, 0)
        now += .250
        assert read() == (501, 0)
        assert read.snapshot(40.) == dict(pair=(501, 0), status="fresh", received_host_s=2.,
                                         received_unix_ns=1797363851110096378, read_host_s=2.25,
                                         age_s=.25, max_age_s=.25)
        now += .001
        assert read() is None
        stale = read.snapshot(40.)
        assert stale["status"] == "stale" and stale["pair"] == (501, 0)
        assert stale["age_s"] == pytest.approx(.251)
        assert stale["received_host_s"] == 2.
        receive(reader.SportModeState_(1, 0, 0, 0.0))
        assert read() == (1, 0)
        assert read.snapshot(40.)["age_s"] == 0.
        assert stale["pair"] == (501, 0)
    subscriber.Close.assert_called_once()


def test_mode_decision_distinguishes_missing_and_expired_feedback(monkeypatch):
    import pytest
    from g1_replay_session import ModeLog

    import g1_replay_monitor as mode
    clock = [30.]
    monkeypatch.setattr(mode.time, "monotonic", lambda: clock[0])
    reader = mode.SportModeReader()
    records = []
    log = ModeLog(reader, 30., lambda event, **fields: records.append(fields))
    assert log.check() is None
    reader.receive(SimpleNamespace(fsm_id=501, fsm_mode=0))
    clock[0] += .25
    assert log.check() == (501, 0)
    clock[0] += .01
    assert log.check() is None
    assert [r["fsm"]["status"] for r in records] == ["missing", "fresh", "stale"]
    assert [r["fsm"]["pair"] for r in records] == [None, (501, 0), (501, 0)]
    assert [r["observed"] for r in records] == [None, (501, 0), None]
    assert [r["passed"] for r in records] == [False, True, False]


def test_read_only_mode_check_waits_then_exits(monkeypatch, capsys):
    from contextlib import nullcontext
    import pytest
    import g1_replay_session as session

    import g1_telemetry
    modes = iter([(1, 0), (501, 1), (501, 0)])
    def record(path, interface, domain, seconds, mode_check):
        assert path == "new.traces" and interface == "test"
        mode_check(lambda: next(modes))
        return {"outcome": "coverage_passed"}
    monkeypatch.setattr(g1_telemetry, "record", record)
    monkeypatch.setattr(REPLAY, "keyboard", lambda: nullcontext(lambda: ""))
    monkeypatch.setattr(REPLAY, "speech_program", lambda: None)
    monkeypatch.setattr(session.time, "sleep", lambda seconds: None)
    REPLAY.check_mode(SimpleNamespace(network_interface="test", domain_id=0, output="new.traces"))
    output = capsys.readouterr().out
    assert output.index("Use the controller") < output.index("stationary standing") < output.index("PASS:")


def test_saved_home_checks_relative_travel_and_prevents_premature_fade():
    import numpy as np
    import pytest
    from g1_replay_session import controlled_release, validate_home, EmergencyStop
    home = np.full(14, .98)
    cfg = SimpleNamespace(lower=[-2]*14, upper=[2]*14, max_displacement=.05, max_velocity=.1, period_s=0)
    validate_home(cfg, home+.01, home+.02, home)
    with pytest.raises(ValueError, match="displacement"):
        validate_home(cfg, np.zeros(14), home, home)
    def send(phase, target):
        assert phase == "return_home"
        np.testing.assert_array_equal(target, home)
        return np.zeros(14), np.zeros(14)
    keys = iter(["", "stop"])
    with pytest.raises(EmergencyStop):
        controlled_release(None, cfg, REPLAY.ARM_KEYS, send, lambda: next(keys), None, lambda msg: None, home)


def test_live_start_envelope_is_checked_against_every_trace_target_and_home():
    import numpy as np
    import pytest
    from g1_replay_session import validate_path

    home = np.full(14, .25)
    points = np.array([np.zeros(14), np.full(14, -.4)])
    cfg = SimpleNamespace(lower=[-2]*14, upper=[2]*14, max_displacement=.5)
    validate_path(cfg, points, home)
    validate_path(cfg, points, home, acquisition=np.full(14, -.1))
    with pytest.raises(ValueError, match="live acquisition"):
        validate_path(cfg, points, home, acquisition=np.full(14, .2))
    with pytest.raises(ValueError, match="live acquisition"):
        validate_path(cfg, points, home, acquisition=np.full(14, -.3))
    with pytest.raises(ValueError, match="Invalid measured"):
        validate_path(cfg, points, home, acquisition=np.full(14, np.nan))
    with pytest.raises(ValueError, match="No acquisition pose"):
        validate_path(cfg, points, np.full(14, .8))


def test_replay_transitions_use_live_start_and_standing_home(monkeypatch):
    import json
    from io import StringIO
    from threading import RLock
    import numpy as np
    import pytest
    import g1_replay_session as session

    now = 0.0
    def advance(seconds):
        nonlocal now
        now += seconds
    monkeypatch.setattr(session.time, "monotonic", lambda: now)
    monkeypatch.setattr(session.time, "sleep", advance)

    keys = REPLAY.ARM_KEYS
    start = np.full(14, .35)
    first = np.full(14, -.1)
    last = np.full(14, .1)
    last[7:] = first[7:]  # Held arm stays inside its own trace envelope.
    home = np.full(14, .2)
    cfg = SimpleNamespace(lower=[-2]*14, upper=[2]*14, max_displacement=4.0,
                          max_tracking_error=.02, max_velocity=.2, max_acceleration=.8,
                          period_s=.02, command_timeout_s=.1, max_measured_velocity=.5)

    # Motion follows each command exactly to isolate phase ordering and targets.
    state = {k.replace(".q", suffix): 0.0 for k in keys for suffix in (".dq", ".tau")}
    state.update(zip(keys, start))
    robot = SimpleNamespace(connect=lambda: None, observation=lambda: state,
                            activate=lambda: None, initial=start, close=lambda: None,
                            lock=RLock(), state_at=now,
                            state=SimpleNamespace(imu_state=SimpleNamespace(rpy=[.01, -.02, 0.], quaternion=[1., 0., 0., 0.]),
                                                  motor_state=[SimpleNamespace(q=i, dq=-i, tau_est=i/2) for i in range(35)]),
                            config=SimpleNamespace(**vars(cfg)), transport=SimpleNamespace(last_active_weight=1.0),
                            tick=0, previous=start, writer=False, fault_context=None)
    def send(command):
        advance(.014)  # 34 ms between replay requests with the 20 ms test period.
        robot.previous = np.array([command[k] for k in keys])
        assert np.all(robot.previous >= robot.config.lower) and np.all(robot.previous <= robot.config.upper)
        if not stuck:
            state.update(command)
    robot.send = send
    def release(robot, cfg, keys, send, poll, record, announce, home):
        np.testing.assert_allclose(robot.previous, home, atol=1e-14)
        record("normal_release_complete")
    monkeypatch.setattr(session, "controlled_release", release)
    for early, stuck in ((False, False), (True, False), (False, True)):
        state.update(zip(keys, start))
        cancel_sent = False
        def poll():
            nonlocal cancel_sent
            if early and not cancel_sent and start[0] - state[keys[0]] > .15:
                cancel_sent = True
                return "complete"
            return "continue"
        log = StringIO()
        damping_events = []
        def execute():
            session.run(robot, cfg, keys, [0, .5], np.array([first, last]), poll, log,
                        lambda: damping_events.append(True), lambda msg: None, 1,
                        read_mode=lambda: session.REGULAR_STANDING, home=home,
                        motion_limits={"target_duration_s": 30., "trace_displacement_rad": .21, "trace_tracking_margin_rad": .015,
                                       "transition_velocity_rad_s": .15, "transition_acceleration_rad_s2": .5})
        if stuck:
            with pytest.raises(RuntimeError, match="could not track"):
                execute()
            assert damping_events == [True]
            requests = [json.loads(line) for line in log.getvalue().splitlines()]
            assert all(abs(s["target"][0] - start[0]) <= cfg.max_tracking_error
                       for s in requests if s["event"] == "sample")
            continue
        execute()
        assert not damping_events
        events = [json.loads(line) for line in log.getvalue().splitlines()]
        approach, back = [e for e in events if e["event"] == "transition"]
        bounds = [e for e in events if e["event"] == "motion_bounds"]
        assert bounds[0]["phase"] == "pre_replay" and bounds[0]["max_velocity_rad_s"] == .15
        assert bounds[-1]["phase"] == "return_home_ramp"
        if not early:
            trace_bounds = bounds[1]
            assert trace_bounds["phase"] == "trace" and trace_bounds["max_velocity_rad_s"] == .2
            np.testing.assert_allclose(trace_bounds["lower_rad"], first - .015)
            np.testing.assert_allclose(trace_bounds["upper_rad"], np.minimum(first + .21, last + .015))
        assert approach["start_rad"] == start.tolist()
        assert approach["target_rad"] == first.tolist()
        assert back["target_rad"] == home.tolist()
        replay = [e for e in events if e["event"] == "sample" and e["phase"] == "replay"]
        if early:
            assert not replay
            assert first[0] < back["start_rad"][0] < start[0]
        else:
            np.testing.assert_allclose(back["start_rad"], last)
            assert replay[0]["target"] == first.tolist()
            assert replay[-1]["target"] == last.tolist()
        completed_ramps = [e for e in events if e["event"] == "ramp_target_sent"]
        assert len(completed_ramps) == (1 if early else 2)
        for event in completed_ramps:
            assert 30.0 <= event["elapsed_s"] <= 30.07
        for sample in (e for e in events if e["event"] == "sample"):
            assert sample["fsm"]["status"] == "synthetic"
            assert sample["fsm"]["pair"] == [501, 0]
            assert sample["fsm"]["received_host_s"] is None
            assert sample["body_measured_rad"] == list(range(29))
            assert sample["body_measured_velocity_rad_s"] == [-i for i in range(29)]
            assert sample["body_estimated_torque_nm"] == [i/2 for i in range(29)]
            assert len(sample["target"]) == len(sample["measured"]) == 14
        assert all(e["pelvis_roll_rad"] == .01 and e["pelvis_pitch_rad"] == -.02
                   for e in events if e["event"] == "sample")
        assert events[-2]["event"] == "normal_release_complete"
        assert events[-1]["early"] == early


def test_transition_can_cross_joint_range_while_trace_keeps_frame_one_excursion():
    import numpy as np
    import pytest
    from g1_replay_session import phase_bounds, validate_motion_limits, validate_path

    cfg = SimpleNamespace(lower=[-2]*14, upper=[2]*14, max_displacement=4,
                          max_velocity=.8, max_acceleration=2)
    limits = {"target_duration_s": 30., "trace_displacement_rad": .05, "transition_velocity_rad_s": .1,
              "transition_acceleration_rad_s2": .5}
    start = np.zeros(14)
    first = start.copy()
    start[10], first[10] = 2, -2
    points = np.array([first, first + .04])
    validate_path(cfg, points, start, acquisition=start)
    validate_motion_limits(cfg, limits, points)
    low, high = phase_bounds(cfg, start, first, .1)
    assert (low[10], high[10]) == (-2, 2)
    assert (low[0], high[0]) == (-.1, .1)
    with pytest.raises(ValueError, match="frame one"):
        validate_motion_limits(cfg, limits, np.array([first, first + .051]))
    with pytest.raises(ValueError, match="rates exceed"):
        validate_motion_limits(cfg, dict(limits, transition_velocity_rad_s=.81), points)


def test_pelvis_fault_records_original_guard_sample_and_preserves_other_faults():
    import pytest
    from g1_replay_session import PelvisTiltDiagnostics

    class Base:
        def _check_state(self, state):
            if self.error:
                raise self.error
            return state.tick

    class Arm(PelvisTiltDiagnostics, Base):
        pass

    arm = Arm()
    arm.config = SimpleNamespace(max_tilt_rad=.05)
    state = SimpleNamespace(tick=189, imu_state=SimpleNamespace(rpy=[-.031, .052, .4], quaternion=[1., 0., 0., 0.]),
                            motor_state=[SimpleNamespace(q=i, dq=-i, tau_est=i/2) for i in range(35)])
    arm.error = None
    assert arm._check_state(state) == 189
    for text in ("Pelvis tilt exceeds the reviewed live-gravity envelope", "Other SDK fault"):
        arm.fault_context = None
        arm.error = RuntimeError(text)
        with pytest.raises(RuntimeError) as exc:
            arm._check_state(state)
        assert exc.value is arm.error
        if text.startswith("Pelvis"):
            assert arm.fault_context == {
                "reason": "pelvis_tilt", "robot_tick": 189, "pelvis_roll_rad": -.031,
                "pelvis_pitch_rad": .052, "pelvis_yaw_rad": .4, "limit_rad": .05, "body_measured_rad": list(range(29)),
                "body_measured_velocity_rad_s": [-i for i in range(29)], "body_estimated_torque_nm": [i/2 for i in range(29)],
                "pelvis_quaternion_wxyz": [1., 0., 0., 0.],
            }
        else:
            assert arm.fault_context is None


def test_compact_feedback_owns_all_sdk_inputs_across_callbacks():
    import copy
    from g1_replay_session import HandoffTransport

    message = SimpleNamespace(tick=17, mode_pr=0, mode_machine=5,
                              motor_state=[SimpleNamespace(q=i, dq=2*i, tau_est=3*i) for i in range(35)],
                              imu_state=SimpleNamespace(quaternion=[1., 0., 0., 0.], rpy=[.02, -.03, 0.]))
    received = []
    backend = SimpleNamespace(connect=lambda cfg, callback: callback(message))
    HandoffTransport(backend, 29, compact_feedback=True).connect(None, received.append)
    first, = received
    message.motor_state[25].q = 77
    message.imu_state.rpy[0] = 1
    assert first.tick == 17 and first.mode_pr == 0 and first.mode_machine == 5
    assert first.motor_state[25] == (25, 50, 75)
    assert first.imu_state.rpy == (.02, -.03, 0.) and first.imu_state.quaternion == (1., 0., 0., 0.)
    assert copy.deepcopy(first) is first
