from pathlib import Path
import json
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'skills/labbook/scripts'))
import g1_trace_replay as cli


def test_registered_source_resolution_uses_content_and_binds_plan(tmp_path):
    csv = tmp_path/'renamed file.csv'
    csv.write_bytes(b'same source bytes')
    plan = tmp_path/'plan.json'
    cli.write_json(plan, {'provenance': {'trace_sha256': cli.sha(csv)}})
    draft = tmp_path/'draft.json'
    cli.write_json(draft, {'reviewed': False})
    entry = dict(plan=plan.name, draft=draft.name, source_sha256=cli.sha(csv),
                 plan_sha256=cli.sha(plan), draft_sha256=cli.sha(draft))
    cfg = {'setups':[entry]}
    for path in [csv,plan]:
        assert cli.source_setup(path,cfg,tmp_path,tmp_path) == (plan,draft,entry)
    plan.write_text('{}')
    with pytest.raises(ValueError,match='digest'):
        cli.source_setup(csv,cfg,tmp_path,tmp_path)


@pytest.mark.parametrize('backend,early,last_source,expected', [
    ('simulation',False,2,True), ('hardware',False,2,False),
    ('simulation',True,2,False), ('simulation',False,1,False),
])
def test_hardware_needs_full_matching_simulated_replay(tmp_path,backend,early,last_source,expected):
    rows = [
        dict(backend=backend,plan_sha256='plan',contract_sha256='setup',body_joint_order=list(range(29))),
        dict(event='sample',phase='replay',trace_time_s=last_source,body_measured_rad=[0]*29,
             body_measured_velocity_rad_s=[0]*29,body_estimated_torque_nm=[0]*29),
        dict(event='normal_release_complete',final_weight=0),dict(event='complete',early=early)]
    path=tmp_path/'trace.jsonl'
    path.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    if expected:
        assert cli.verify_log(path,'plan','setup',2)==1
    else:
        with pytest.raises(ValueError):
            cli.verify_log(path,'plan','setup',2)


def test_new_csv_does_not_inherit_another_plans_review(tmp_path):
    from test_replay_unitree_g1 import write_combined_trace, write_urdf

    source = tmp_path/'left-forward.csv'
    urdf = tmp_path/'robot.urdf'
    template = tmp_path/'template.json'
    write_combined_trace(source)
    write_urdf(urdf)
    cli.write_json(template, dict(reviewed=False, emergency_damping={'reviewed':False},
                                  replay_scope={'stretch':9}, arm_sdk={'max_velocity':.1,'max_acceleration':.5}))
    config = dict(setups=[], urdf=urdf.name, template=template.name)
    plan, draft, entry = cli.source_setup(source, config, tmp_path, tmp_path)
    first_sha = cli.sha(plan)
    assert not entry and cli.document(draft)['reviewed'] is False
    renamed = tmp_path/'another path.csv'
    source.rename(renamed)
    assert cli.source_setup(renamed, config, tmp_path, tmp_path)[0] == plan
    renamed.write_bytes(renamed.read_bytes().replace(b'0.01', b'0.02'))
    next_plan, next_draft, entry = cli.source_setup(renamed, config, tmp_path, tmp_path)
    assert cli.sha(next_plan) != first_sha and not entry
    assert cli.document(next_draft)['replay_plan_sha256'] == cli.sha(next_plan)


def test_batch_stops_before_motion_on_missing_rehearsal(tmp_path, monkeypatch):
    from types import SimpleNamespace
    cfg = tmp_path/'config.json'
    cli.write_json(cfg, {'workspace':'.','output':'.','setups':[]})
    traces = [Path('first.csv'),Path('second.csv')]
    args = SimpleNamespace(traces=traces, config=cfg, all=False, remaining=False,
                           backend='physical', enable_motion=True)
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: True)
    calls=[]
    def first_pass(request, *, verify_only=False, host_lock_held=False):
        calls.append((request.trace, verify_only))
        if request.trace == traces[1]:
            raise ValueError('not rehearsed')
    monkeypatch.setattr(cli, 'run', first_pass)
    with pytest.raises(ValueError, match='not rehearsed'):
        cli.run_selected(args)
    assert calls == [(traces[0],True),(traces[1],True)]


def test_batch_preserves_order_and_stops_on_fault(tmp_path, monkeypatch):
    from types import SimpleNamespace
    cfg=tmp_path/'config.json'
    cli.write_json(cfg,{'workspace':'.','output':'.','setups':[]})
    paths=[Path(n) for n in ('a.csv','b.csv','c.csv')]
    args=SimpleNamespace(traces=paths,config=cfg,all=False,remaining=False,
                         backend='physical',enable_motion=True)
    monkeypatch.setattr(sys.stdin,'isatty',lambda:True)
    calls=[]
    def replay(request, *, verify_only=False, host_lock_held=False):
        if not verify_only:
            assert host_lock_held
            calls.append(request.trace)
            if request.trace==paths[1]:
                raise RuntimeError('guard stop')
    monkeypatch.setattr(cli,'run',replay)
    with pytest.raises(RuntimeError,match='guard stop'):
        cli.run_selected(args)
    assert calls==paths[:2]


def test_review_cannot_inherit_a_different_speed_limit():
    from copy import deepcopy
    draft = dict(arm_sdk={'max_velocity':0.1}, motion_limits={}, replay_scope={}, replay_plan_sha256='p',
                 urdf_sha256='u', robot_serial='g1', firmware='1', payload_and_tool_model='hands',
                 mode_and_manufacturer_procedure='Regular', support_and_stop_procedure='gantry',
                 emergency_damping={'sha256':'d','reviewed':False})
    signed = deepcopy(draft)
    signed['emergency_damping']['reviewed'] = True
    cli.verify_review_settings(draft,signed)
    signed['arm_sdk']['max_velocity']=0.2
    with pytest.raises(ValueError, match='arm_sdk'):
        cli.verify_review_settings(draft,signed)


def test_rate_review_matches_nonuniform_clock_and_describes_palm_motion(tmp_path):
    from g1_replay_rates import peak_rates
    urdf = tmp_path / 'g1.urdf'
    urdf.write_text('''<robot name="test">
        <joint name="left_elbow_joint" type="revolute"><parent link="torso_link"/>
        <child link="forearm"/><axis xyz="0 1 0"/></joint>
        <joint name="palm" type="fixed"><parent link="forearm"/><child link="left_hand_palm_link"/>
        <origin xyz="1 0 0"/></joint></robot>''')
    limits = dict(max_velocity=0.1, max_acceleration=0.5)
    speed, accel = peak_rates([0, .5, 2], [[0], [.25], [.25]], ['kLeftElbow.q'], urdf, 2, limits)
    assert (speed['value'], speed['playback_s'], speed['source_s']) == (.25, .5, .25)
    assert (accel['value'], accel['playback_s']) == (.25, 0)
    assert 'down' in speed['motion'] and 'torso' in speed['motion']


@pytest.mark.parametrize('response', ['yes', '', 'noninteractive'])
def test_rate_decision_publishes_only_explicit_acceptance(tmp_path, monkeypatch, response):
    from types import SimpleNamespace
    from test_replay_unitree_g1 import write_combined_trace, write_urdf
    trace, urdf, template = (tmp_path / name for name in ('trace.csv', 'g1.urdf', 'setup.json'))
    write_combined_trace(trace)
    write_urdf(urdf)
    baseline = dict(reviewed=False, emergency_damping={'reviewed': False}, replay_scope={'stretch': 2},
                    arm_sdk={'max_velocity': .08, 'max_acceleration': .5, 'max_measured_velocity': .5})
    cli.write_json(template, baseline)
    cfg = dict(output='out', template=template.name, urdf=urdf.name, setups=[])
    args = SimpleNamespace(stretch=1, review_rates=tmp_path / 'decision')
    monkeypatch.setattr(sys.stdin, 'isatty', lambda: response != 'noninteractive')
    monkeypatch.setattr('builtins.input', lambda _: response)
    if response != 'yes':
        with pytest.raises(ValueError, match='cancelled|interactive terminal'):
            cli.review_rates([trace], cfg, tmp_path, args)
        assert not args.review_rates.exists()
        return
    cli.review_rates([trace], cfg, tmp_path, args)
    (entry,) = cli.document(args.review_rates / 'replay.json')['setups']
    assert entry['rate_review']['decision'] == 'accepted'
    draft = cli.document(tmp_path / entry['draft'])
    assert draft['reviewed'] is False and draft['replay_scope']['stretch'] == 1
    for peak in entry['rate_review']['peaks']:
        assert draft['arm_sdk'][peak['field']] == cli.math.nextafter(abs(peak['value']), cli.math.inf)
    assert draft['arm_sdk']['max_measured_velocity'] == .5
    assert cli.document(template) == baseline and 'completed_log' not in entry


def test_batch_reviews_per_gesture_limits_together_but_separates_payloads(tmp_path, monkeypatch):
    from copy import deepcopy

    pending = []
    for i, payload in enumerate(['hands', 'hands', 'other']):
        label = f'gesture-{i}'
        plan = tmp_path / (label + '.json')
        cli.write_json(plan, dict(provenance={}, label=label))
        setup = dict(replay_plan_sha256=cli.sha(plan), robot_serial='serial', firmware='fw', urdf_sha256='urdf',
                     payload_and_tool_model=payload, mode_and_manufacturer_procedure='Regular',
                     support_and_stop_procedure='gantry', emergency_damping={'reviewed': False, 'sha256': 'd'},
                     replay_scope={'label': label, 'stretch': i + 8}, operator_notes=f'note {i}',
                     arm_sdk={'max_velocity': .10 + i / 100, 'max_acceleration': .50 + i / 10},
                     motion_limits={'trace_displacement_rad': 1.7 + i / 10}, reviewed=False)
        draft = tmp_path / (label + '.draft.json')
        cli.write_json(draft, setup)
        params = dict(label=label, stretch=i + 8, plan=plan, contract=draft, damping_command=tmp_path / 'damp')
        pending.append((setup, tmp_path / (label + '.approved.json'), params, {'notebook': '.'}, tmp_path))

    presented = []
    def review(doc, *_):
        presented.append(deepcopy(doc))
        doc['reviewed'] = True
        doc['emergency_damping']['reviewed'] = True

    checked = []
    monkeypatch.setattr(cli.runner, 'review_setup', review)
    monkeypatch.setattr(cli.runner, 'execute', lambda args: checked.append(cli.document(args.contract)))
    monkeypatch.setattr(cli, 'archive', lambda *args: None)
    cli.review_matching_setups([*pending, pending[0]])
    assert len(presented) == 1 and len(checked) == 2
    for i, (draft, receipt, _, _, _) in enumerate(pending[:2]):
        assert draft['operator_notes'] in presented[0]['operator_notes']
        assert draft['replay_scope']['label'] in presented[0]['operator_notes']
        assert f"{draft['arm_sdk']['max_acceleration']:.9g} rad/s²" in presented[0]['operator_notes']
        saved = cli.document(receipt)
        assert saved == checked[i] and len(saved['reviewed_together']) == 2
        for k in ('arm_sdk', 'motion_limits', 'replay_scope', 'operator_notes'):
            assert saved[k] == draft[k]
    assert not pending[2][1].exists()
