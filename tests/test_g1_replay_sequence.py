import gzip
import hashlib
from io import StringIO
import json
from pathlib import Path
import sys
from threading import RLock
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'skills/labbook/scripts'))
import g1_replay_sequence as series
from g1_replay_monitor import SportModeReader


@pytest.mark.parametrize('action', ['continue', 'complete', 'stop', 'stale_mode', 'changed_mode', 'early_change', 'recovered'])
def test_three_unrelated_plans_one_acquisition(action, tmp_path, monkeypatch):
    clock = [0.0]
    def advance(dt):
        clock[0] += dt
    monkeypatch.setattr(series.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(series.time, 'sleep', advance)
    keys = series.runner.ARM_KEYS
    home = np.full(14, .3)
    cfg = SimpleNamespace(lower=[-2]*14, upper=[2]*14, max_displacement=4., max_tracking_error=.02,
                          max_measured_velocity=.5, period_s=.02, command_timeout_s=.1)
    state = {k.replace('.q', suffix): 0. for k in keys for suffix in ('.dq', '.tau')}
    state.update(zip(keys, home))
    activity = []
    robot = SimpleNamespace(initial=home, previous=home, config=SimpleNamespace(**vars(cfg)), lock=RLock(),
                            state_at=0., tick=1, writer=False, fault_context=None,
                            transport=SimpleNamespace(last_active_weight=1.0),
                            state=SimpleNamespace(motor_state=[SimpleNamespace(q=0., dq=0., tau_est=0.)]*29,
                                imu_state=SimpleNamespace(rpy=[0.]*3, quaternion=[1., 0., 0., 0.])),
                            observation=lambda: state, connect=lambda: activity.append('connect'),
                            activate=lambda: activity.append('activate'), close=lambda: activity.append('close'))
    def send(command):
        robot.previous = np.array([command[k] for k in keys])
        assert np.all(robot.previous >= robot.config.lower) and np.all(robot.previous <= robot.config.upper)
        state.update(command)
    robot.send = send
    def release(robot, cfg, keys, send, poll, record, announce, target):
        np.testing.assert_allclose(robot.previous, home)
        activity.append('release')
        record('normal_release_complete', final_weight=0.)
    monkeypatch.setattr(series, 'controlled_release', release)
    parts = []
    for i, (label, first, last) in enumerate([('reach', .12, .17), ('lift', -.03, .09), ('bend', .21, .26)]):
        parts.append(SimpleNamespace(label=label, display_name=label, plan_sha256=str(i), stretch=2.,
                     times=np.array([0., .1, .32+i*.02]), positions=np.tile([[first], [first], [last]], (1, 14)),
                     contract=dict(arm_sdk=dict(max_velocity=.25+i*.02, max_acceleration=.8),
                     motion_limits=dict(target_duration_s=1., trace_displacement_rad=.3, trace_tracking_margin_rad=.02,
                                        transition_velocity_rad_s=.45, transition_acceleration_rad_s2=1.))))
    messages = []
    fired = False
    test_mode = action in ('stale_mode', 'changed_mode', 'early_change', 'recovered')

    def receive(submode):
        reader.receive(SimpleNamespace(fsm_id=501, fsm_mode=submode))

    if test_mode:
        reader = SportModeReader()
        receive(0)
        def activate():
            activity.append('activate')
            reader.written(1., clock[0])
        robot.activate = activate
    else:
        def reader():
            return series.REGULAR_STANDING

    def announce(message):
        messages.append(message)
        if test_mode and message.startswith('Replay fault'):
            # A fresh update between the decision and the fault log must not overwrite the evidence.
            receive(0)

    def poll():
        nonlocal fired
        if action == 'changed_mode':
            receive(int(messages[-1].startswith('Holding the first pose')))
        if action in ('early_change', 'recovered'):
            # Arm weight has been requested. The first ramp starts before the change.
            receive(int(.02 <= clock[0] and (action == 'early_change' or clock[0] < .18)))
        if not fired and messages and messages[-1].startswith('Moving to the first pose of lift'):
            fired = True
            return action
        return 'continue'
    log = StringIO()
    def execute():
        series.play(robot, cfg, parts, home, poll, log, lambda: activity.append('damp'),
                    announce, reader)
    if test_mode and action != 'recovered':
        with pytest.raises(RuntimeError, match='before starting playback'):
            execute()
        assert activity == ['connect', 'activate', 'close', 'damp']
        events = [json.loads(line) for line in log.getvalue().splitlines()]
        assert not any(e.get('phase') == 'replay' for e in events)
        decision, = [e for e in events if e['event'] == 'locomotion_mode_decision'
                     and e['phase'] == 'before_playback']
        fault, = [e for e in events if e['event'] == 'fault']
        assert fault['phase'] == 'before_playback'
        assert 'reach stopped before starting playback' in fault['detail']
        assert 'Required FSM/submode 501/0' in fault['detail']
        assert not decision['passed'] and decision['required'] == [501, 0]
        assert fault['last_mode_decision'] == {k: decision[k] for k in fault['last_mode_decision']}
        snapshot = decision['fsm']
        assert snapshot['received_unix_ns'] > 0
        assert snapshot['read_host_s'] - snapshot['received_host_s'] == pytest.approx(snapshot['age_s'])
        if action == 'stale_mode':
            assert fault['reason'] == 'fsm_stale' and 'limit 250 ms' in fault['detail']
            assert snapshot['pair'] == [501, 0] and snapshot['status'] == 'stale'
            assert snapshot['age_s'] > .25 and decision['observed'] is None
        else:
            assert fault['reason'] == 'fsm_submode_mismatch'
            assert 'Received 501/1 (fresh, 0.0 ms old)' in fault['detail']
            assert snapshot['pair'] == decision['observed'] == [501, 1]
            assert snapshot['status'] == 'fresh' and snapshot['age_s'] == 0.
        assert reader() == (501, 0)
        if action in ('early_change', 'stale_mode'):
            alert, = [e for e in events if e['event'] == 'locomotion_mode_alert' and e['action'] == 'warning']
            acquire, play = [e for e in events if e['event'] == 'operator_continue']
            assert acquire['phase'] == 'acquisition' and play['phase'] == 'ready_to_replay'
            assert alert['phase'] == 'pre_replay' and alert['sdk_weight'] == 1.
            assert acquire['host_elapsed_s'] <= alert['sdk_write_finished_s'] < alert['host_elapsed_s']
            assert alert['host_elapsed_s'] < play['host_elapsed_s'] <= fault['host_elapsed_s']
            assert any('Enter while blocked requests Damping' in m for m in messages)
            assert not any('Press Enter to replay' in m for m in messages)
        return
    if action == 'stop':
        with pytest.raises(series.EmergencyStop):
            execute()
        assert activity == ['connect', 'activate', 'close', 'damp']
        return
    execute()
    assert activity == ['connect', 'activate', 'release', 'close']
    events = [json.loads(line) for line in log.getvalue().splitlines()]
    if action == 'recovered':
        assert [e['action'] for e in events if e['event'] == 'locomotion_mode_alert'] == ['warning', 'cleared']
        assert all(e['passed'] for e in events if e['event'] == 'locomotion_mode_decision')
    transitions = [r for r in events if r['event'] == 'transition']
    assert transitions[0]['phase'] == 'pre_replay'
    assert transitions[-1]['phase'] == 'return_home_ramp'
    assert transitions[-1]['target_rad'] == home.tolist()
    expected_count = 1 if action == 'complete' else len(parts)
    assert [r['label'] for r in events if r['event'] == 'segment_complete'] == [m.label for m in parts[:expected_count]]
    if action == 'continue':
        checks = [e for e in events if e['event'] == 'locomotion_mode_decision'
                  and e['phase'] == 'before_playback']
        assert [e['segment_index'] for e in checks if e['passed']] == [0, 1, 2]
        assert all(e['fsm']['status'] == 'synthetic' for e in events if e['event'] == 'sample')
        for step, before, after in zip(transitions[1:-1], parts[:-1], parts[1:], strict=True):
            assert step['phase'] == 'between_traces'
            np.testing.assert_allclose(step['start_rad'], before.positions[-1])
            assert step['target_rad'] == after.positions[0].tolist()
        assert [r['max_velocity_rad_s'] for r in events if r['event']=='motion_bounds' and r['phase']=='trace'] == [
            m.contract['arm_sdk']['max_velocity'] for m in parts]
        assert len([r for r in events if r['event']=='checkpoint' and r['phase']=='ready_to_replay']) == 3
    spec = dict(segments=[dict(plan_sha256=m.plan_sha256, first_rad=m.positions[0].tolist(),
                               duration_s=m.times[-1]/m.stretch) for m in parts])
    identity = hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()
    header = dict(sequence_sha256=identity, backend='simulation', spec=spec)
    path = tmp_path/'sequence.jsonl.gz'
    path.write_bytes(gzip.compress((json.dumps(header)+'\n'+log.getvalue()).encode()))
    done, early = series.verify_capture(path, identity, 'simulation')
    assert len(done) == expected_count and early == (action == 'complete')


@pytest.mark.parametrize('pair,status,reason,detail', [
    (None, 'missing', 'fsm_missing', 'No locomotion feedback received'),
    ((1, 0), 'fresh', 'fsm_id_mismatch', 'Received 1/0 (fresh, 28.9 ms old)'),
    ((501, 1), 'fresh', 'fsm_submode_mismatch', 'Received 501/1 (fresh, 28.9 ms old)'),
])
def test_mode_rejection_from_decision(pair, status, reason, detail):
    snapshot = dict(pair=pair, status=status, age_s=.028878 if pair else None)
    decision = dict(phase='between_traces', required=(501, 0), fsm=snapshot)
    error = series.ModeRejection('lift', decision)
    assert error.reason == reason
    assert 'lift stopped before approaching the first pose' in str(error)
    assert detail in str(error)


def test_hardware_sequence_requires_matching_rehearsal_before_transport(tmp_path, monkeypatch):
    import g1_trace_replay as cli
    from copy import deepcopy

    contract = dict(replay_plan_sha256='a', replay_scope=dict(stretch=1, label='one'),
                    arm_sdk=dict(max_velocity=.2, max_acceleration=.8, max_measured_velocity=.5),
                    motion_limits=dict(trace_displacement_rad=.7), robot_serial='robot1')
    draft = tmp_path/'draft.json'
    cli.write_json(draft, contract)
    cfg = dict(runner_sha256={}, archive_root='archive')
    def member(name):
        return SimpleNamespace(label=name, contract=deepcopy(contract), params={'home_position':draft},
                               source_sha='src-'+name, plan_sha256='plan-'+name, draft=draft,
                               stretch=1, positions=np.zeros((2,14)), duration=.2)
    parts = [member('one'),member('two')]
    monkeypatch.setattr(series, 'execute', lambda *args: pytest.fail('unexpected transport'))
    with pytest.raises(ValueError, match='exact ordered selection'):
        cli.play_sequence(parts, cfg, tmp_path, simulated=False, check_only=True)
    parts[1].contract['arm_sdk']['max_measured_velocity'] = .7
    with pytest.raises(ValueError, match='common robot'):
        cli.play_sequence(parts, cfg, tmp_path, simulated=False, check_only=True)
    assert not (tmp_path/'archive').exists()
