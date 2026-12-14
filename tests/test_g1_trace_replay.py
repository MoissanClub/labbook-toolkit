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
