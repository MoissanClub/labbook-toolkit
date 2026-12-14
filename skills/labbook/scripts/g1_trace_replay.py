"""Resolve a G1 trace by content and use the existing single-segment replay engine."""
import argparse
from contextlib import ExitStack, nullcontext
from copy import deepcopy
from datetime import date
import fcntl
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
from unittest.mock import patch

from archive_hardware_review import archive
from g1_replay_voice import RobotAnnouncements, test_speaker
import replay_unitree_g1 as runner

TOOLS = Path(__file__).resolve().parent
DEFAULT_CONFIG = TOOLS.parents[3] / "robotics-traces/embodiment/g1_29dof/pc2-replay.json"


def stream_hash(stream):
    digest = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b''):
        digest.update(block)
    return digest.hexdigest()


def sha(path):
    with path.open('rb') as stream:
        return stream_hash(stream)


def document(path):
    return json.loads(path.read_bytes())


def write_json(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode='w') as f:
        temp = Path(f.name)
        try:
            json.dump(data, f, indent=2, allow_nan=False)
            f.write('\n')
            f.flush()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)


def source_setup(trace, config, root, work):
    digest = sha(trace)
    if trace.suffix.lower() not in {'.json', '.csv'}:
        raise ValueError('Expected a combined simulation CSV or single-segment trajectory plan JSON.')
    field = 'plan_sha256' if trace.suffix.lower() == '.json' else 'source_sha256'
    matches = [entry for entry in config['setups'] if entry[field] == digest]
    if len(matches) > 1:
        raise ValueError('Multiple prepared plans match this source. Pass the intended plan JSON.')
    if matches:
        entry = matches[0]
        plan, draft = root / entry['plan'], root / entry['draft']
        if sha(plan) != entry['plan_sha256'] or sha(draft) != entry['draft_sha256']:
            raise ValueError('Prepared plan or setup differs from its registered digest.')
        if document(plan)['provenance']['trace_sha256'] != entry['source_sha256']:
            raise ValueError('The prepared plan identifies a different source CSV.')
        return plan, draft, entry

    # New inputs get an unsigned draft under the existing hardware ceilings.
    folder = work / 'inputs' / digest
    folder.mkdir(parents=True, exist_ok=True)
    plan = folder / 'plan.json'
    if trace.suffix.lower() == '.csv':
        label = f'trace-{digest[:16]}'
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            prepared = Path(tmp) / 'plan.json'
            runner.prepare(SimpleNamespace(trace=trace, label=label, urdf=root / config['urdf'], output=prepared))
            if document(prepared)['provenance']['trace_sha256'] != digest:
                raise ValueError('Trace changed during preparation.')
            if plan.exists() and sha(plan) != sha(prepared):
                raise ValueError('Cached plan differs from the supplied trace.')
            prepared.replace(plan)
    else:
        plan = trace
        label, = document(plan)['segments']
    times, _, points = runner.check_plan(document(plan), label, root / config['urdf'])
    import numpy as np
    template = document(root / config['template'])
    if template['reviewed'] is not False or template['emergency_damping']['reviewed'] is not False:
        raise ValueError('Expected an unsigned setup template.')
    dt = np.diff(times)
    velocity = np.diff(points, axis=0) / dt[:, None]
    intervals = np.r_[dt[0], (dt[:-1] + dt[1:]) / 2, dt[-1]]
    acceleration = np.diff(np.pad(velocity, ((1, 1), (0, 0))), axis=0) / intervals[:, None]
    arm = template['arm_sdk']
    stretch = max(template['replay_scope']['stretch'], math.ceil(abs(velocity).max() / arm['max_velocity']),
                  math.ceil(math.sqrt(abs(acceleration).max() / arm['max_acceleration'])))
    template['replay_scope'].update(label=label, stretch=float(stretch))
    template['operator_notes'] = 'New trace using the configured gantry setup. Confirm its swept path and payload at review.'
    template['replay_plan_sha256'] = sha(plan)
    draft = folder / 'draft.json'
    write_json(draft, template)
    return plan, draft, {}


def verify_log(path, plan_digest, contract_digest, duration, backend="simulation"):
    """Check the actual saved run, including same-tick body fields and the release outcome."""
    opener = gzip.open if path.suffix == '.gz' else open
    count = 0
    release = False
    last_source = None
    with opener(path, 'rt') as stream:
        header = json.loads(next(stream))
        if (header['backend'] != backend or header['plan_sha256'] != plan_digest
                or header['contract_sha256'] != contract_digest or len(header['body_joint_order']) != 29):
            raise ValueError(f'{backend} log header does not match the plan and setup.')
        last = header
        for line in stream:
            last = json.loads(line)
            if last['event'] == 'sample':
                if any(len(last[k]) != 29 for k in ('body_measured_rad', 'body_measured_velocity_rad_s', 'body_estimated_torque_nm')):
                    raise ValueError(f'Incomplete 29-joint {backend} sample.')
                count += 1
                if last['phase'] == 'replay':
                    last_source = last['trace_time_s']
            if last['event'] == 'normal_release_complete':
                release = last.get('final_weight') == 0
    if (not count or last_source is None or not math.isclose(last_source, duration, abs_tol=1e-9, rel_tol=0)
            or not release or last['event'] != 'complete' or last['early']):
        raise ValueError(f'{backend} replay ended before full playback and normal release.')
    return count


def verify_rehearsal(entry, cache, root, draft, plan_hash, duration):
    direct = entry.get('rehearsal_log')
    record = cache / 'rehearsal.json'
    actual = sha(draft)
    if record.is_file():
        rec = document(record)
        if rec.get('passed') is not True:
            raise ValueError('The latest rehearsal is incomplete or failed. Inspect the saved simulation trace.')
        log = Path(rec['archive'])
    elif direct:
        log = root / direct
        rec = None
    else:
        record = root / entry['rehearsal_record'] if entry.get('rehearsal_record') else record
        if not record.is_file():
            raise ValueError('Run replay-simulation.sh with this trace first. Full rehearsal is pending.')
        rec = document(record)
        log = record.parent / rec['archive']
    if rec is not None:
        if rec['passed'] is not True or rec['plan_sha256'] != plan_hash or rec['draft_sha256'] != actual:
            raise ValueError('Rehearsal receipt does not match this plan and unsigned setup.')
        if rec.get('simulation_domain_id') is not None:
            # SimulationTransport may use an isolated local lease. Nothing else may differ.
            cfg = document(draft)
            cfg['arm_sdk']['domain_id'] = rec['simulation_domain_id']
            sim_bytes = (json.dumps(cfg, indent=2)+'\n').encode()
            sim_hash = hashlib.sha256(sim_bytes).hexdigest()
            if rec['simulation_contract_sha256'] != sim_hash:
                raise ValueError('Simulation setup differs beyond the documented local lease.')
            actual = sim_hash
    return verify_log(log, plan_hash, actual, duration)


def verify_review_settings(draft, receipt):
    # Review changes operator attestations. Every setting that drives the robot must still
    # match the exact draft that completed rehearsal, including the independent Damping helper.
    for key in ('arm_sdk', 'motion_limits', 'replay_scope', 'replay_plan_sha256',
                'urdf_sha256', 'robot_serial', 'firmware', 'payload_and_tool_model',
                'mode_and_manufacturer_procedure', 'support_and_stop_procedure'):
        if draft[key] != receipt.get(key):
            raise ValueError(f'Reviewed {key} differs from the rehearsed setup.')
    for key, value in draft['emergency_damping'].items():
        if key != 'reviewed' and receipt['emergency_damping'].get(key) != value:
            raise ValueError('Reviewed Damping helper differs from the rehearsed setup.')


def persist(log, directory):
    directory.mkdir(parents=True, exist_ok=True)
    dest = directory / (log.name+'.gz')
    with tempfile.NamedTemporaryFile(dir=directory, delete=False) as f:
        temp = Path(f.name)
    try:
        with log.open('rb') as src, gzip.open(temp, 'wb', compresslevel=4) as out:
            shutil.copyfileobj(src, out)
        with gzip.open(temp, 'rb') as check:
            if stream_hash(check) != sha(log):
                raise OSError('Trace archive verification failed.')
        temp.replace(dest)
    finally:
        temp.unlink(missing_ok=True)
    return dest


def run(args, *, verify_only=False, host_lock_held=False):
    launcher_sha = sha(Path(__file__))
    config_path = args.config.resolve(strict=True)
    config = document(config_path)
    root = (config_path.parent/config['workspace']).resolve()
    for name, digest in config['runner_sha256'].items():
        if sha(TOOLS / name) != digest:
            raise ValueError('Installed replay engine differs from the configured source fingerprint.')
    trace = args.trace.resolve(strict=True)
    if args.backend == 'simulation' and trace.name.lower().endswith(('.jsonl', '.jsonl.gz')):
        renderer = config['pose_renderer']
        script = root / renderer['script']
        if sha(script) != renderer['sha256']:
            raise ValueError('Measured-pose renderer does not match the configured revision.')
        command = [sys.executable, str(script), 'poses', str(trace)]
        if args.viewer:
            command.append('--viewer')
        subprocess.run(command, check=True)
        return
    if getattr(args, 'viewer', False):
        raise ValueError('The pose viewer takes a measured JSONL or JSONL.gz capture.')
    output_dir = root / config['output']
    work = output_dir / 'trace-replay'
    work.mkdir(exist_ok=True)
    input_bytes = trace.read_bytes()
    input_sha = hashlib.sha256(input_bytes).hexdigest()
    plan, draft, entry = source_setup(trace, config, root, work)
    data = document(plan)
    label, = data['segments']
    setup = document(draft)
    scope = setup['replay_scope']
    plan_hash = sha(plan)
    resolved_input_sha = plan_hash if trace.suffix.lower() == '.json' else data['provenance']['trace_sha256']
    if input_sha != resolved_input_sha:
        raise ValueError('Input changed while selecting its setup.')
    if setup['replay_plan_sha256'] != plan_hash or scope['label'] != label:
        raise ValueError('Draft does not match the plan.')
    if not math.isfinite(scope['stretch']) or scope['stretch'] < 1:
        raise ValueError('Expected a finite duration multiplier of at least one.')
    duration = data['segments'][label][-1]['time_s']
    binding_bytes = (sha(draft) + plan_hash + json.dumps(config['runner_sha256'], sort_keys=True)).encode()
    binding = hashlib.sha256(binding_bytes).hexdigest()
    cache = work / 'setups' / binding
    cache.mkdir(parents=True, exist_ok=True)
    print(f"{label} · {len(data['segments'][label])} frames · {duration*scope['stretch']:.2f} s playback "
          f"· stretch {scope['stretch']:g}\nPlan {plan_hash}", flush=True)
    params = dict(label=label, plan=plan, contract=draft, stage='replay', stretch=scope['stretch'],
                  sdk_checkout=root / config['sdk'], urdf=root / config['urdf'], home_position=root / config['home'],
                  damping_command=root / config['damping'])
    if args.backend == 'simulation' and args.check:
        runner.check_plan(data, label, params['urdf'])
        print('Plan resolved. Simulation did not start.')
        return
    receipt = cache / 'approved.json'
    if not receipt.exists() and 'approved_receipt' in entry:
        receipt = root / entry['approved_receipt']
        if sha(receipt) != entry['approved_sha256']:
            raise ValueError('Registered review has changed.')
    archive_root = root / config['archive_root']/(date.today().isoformat()+'-g1-29-trace-replay')/plan_hash
    if args.backend == 'physical':
        verify_rehearsal(entry, cache, root, draft, plan_hash, duration)
        if receipt.is_file():
            verify_review_settings(setup, document(receipt))
        if verify_only:
            return (setup, receipt, params, config, root) if not receipt.exists() else None
        if (args.review or args.enable_motion) and not receipt.exists():
            print('This plan needs its first on-site setup review.', flush=True)
            runner.execute(SimpleNamespace(**params, mode='review', output=receipt))
            stored_review = archive(root / config['notebook'], 'g1_29', receipt)
            print(f'Saved review {stored_review}', flush=True)
        if not receipt.is_file():
            raise ValueError('This exact plan needs its first on-site setup review. Run replay-physical.sh TRACE --review.')
        params['contract'] = receipt
        runner.execute(SimpleNamespace(**params, mode='check'))
        if not args.enable_motion:
            return
        if not sys.stdin.isatty():
            raise ValueError('Use an interactive PC2 terminal for motion.')
        print('Confirm gantry support, clearance for the full path and the independent stop before acquisition.', flush=True)
    tag = 'sim' if args.backend == 'simulation' else 'hardware'
    log = output_dir / f'{plan_hash}.{tag}.{time.time_ns()}.jsonl'
    with ExitStack() as resources:
        try:
            if not host_lock_held:
                lock = resources.enter_context((output_dir / 'november-series.lock').open('a'))
                access = fcntl.LOCK_SH if args.backend == 'simulation' else fcntl.LOCK_EX
                fcntl.flock(lock, access | fcntl.LOCK_NB)
            setup_lock = resources.enter_context((cache / 'replay.lock').open('a'))
            fcntl.flock(setup_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('PC2 is busy with an active replay. Wait for it to finish.') from None
        if args.backend == 'simulation':
            # The MuJoCo transport uses this field only for the SDK's local writer lease.
            # A distinct lease allows concurrent offline runs while the shared lock excludes hardware.
            setup['arm_sdk']['domain_id'] = 90 + int(plan_hash[:8], 16) % 128
            params['contract'] = cache / 'simulation-contract.json'
            write_json(params['contract'], setup)
            write_json(cache / 'rehearsal.json', dict(passed=False, log=log.name))
        try:
            if args.backend == 'simulation':
                # Dedicated simulation process. Hardware always uses the real terminal checkpoints.
                with patch.object(runner, 'keyboard', return_value=nullcontext(lambda: 'continue')), \
                        patch.object(runner, 'speech_program', return_value=['true']):
                    runner.execute(SimpleNamespace(**params, mode='rehearse', output=log))
            else:
                # Route the existing phase callbacks to the robot. Keep the pinned control engine intact.
                with RobotAnnouncements(label) as speaker, patch.object(runner, 'EnglishAnnouncements', return_value=speaker):
                    runner.execute(SimpleNamespace(**params, mode='execute', output=log))
        finally:
            if log.is_file():
                archive_path = persist(log, archive_root)
                record = dict(backend=args.backend, trace_path=str(trace), source_sha256=data['provenance'].get('trace_sha256'),
                              input_sha256=input_sha, plan_sha256=plan_hash, draft_sha256=sha(draft),
                              effective_contract_sha256=sha(params['contract']), plan_file='plan.json',
                              home_sha256=sha(params['home_position']), runner_sha256=config['runner_sha256'],
                              launcher_sha256=launcher_sha, sdk_revision=scope['sdk_revision'],
                              archive=archive_path.name, raw_sha256=sha(log))
                if args.backend == 'physical':
                    record['announcements'] = dict(backend='Unitree G1 AudioClient', language='English',
                                                   speaker_id=1, module_sha256=sha(TOOLS / 'g1_replay_voice.py'))
                for name, path in [('plan.json', plan), ('draft.json', draft),
                                   (f"contract.{record['effective_contract_sha256']}.json", params['contract'])]:
                    destination = archive_root / name
                    if not destination.exists():
                        shutil.copyfile(path, destination)
                    elif sha(destination) != sha(path):
                        # A later hardware review or setup can reuse a trajectory on the same day.
                        destination = archive_root / f'{sha(path)}.{name}'
                        shutil.copyfile(path, destination)
                    if name == 'draft.json':
                        record['draft_file'] = destination.name
                if trace.suffix.lower() == '.csv':
                    source = archive_root / f'source.{input_sha}.csv.gz'
                    if not source.exists():
                        source.write_bytes(gzip.compress(input_bytes, mtime=0))
                    record['source_file'] = source.name
                write_json(archive_root / (log.stem + '.evidence.json'), record)
                print(f'Saved {archive_path}', flush=True)
        count = verify_log(archive_path, plan_hash, sha(params['contract']), duration, args.backend)
        if args.backend == 'simulation':
            summary = dict(passed=True, plan_sha256=plan_hash, draft_sha256=sha(draft),
                           archive=archive_path.name, samples=count, last_source_s=duration, normal_release=True,
                           simulation_domain_id=setup['arm_sdk']['domain_id'], simulation_contract_sha256=sha(params['contract']))
            write_json(archive_root / (log.stem + '.rehearsal.json'), summary)
            write_json(cache / 'rehearsal.json', dict(summary, archive=str(archive_path)))
            print(f'Full rehearsal passed with {count} whole-body samples.', flush=True)
        else:
            write_json(archive_root / (log.stem + '.completion.json'),
                       dict(samples=count, plan_sha256=plan_hash, last_source_s=duration, normal_release=True))
            print(f'Physical replay completed with {count} whole-body samples and normal release.', flush=True)


def review_matching_setups(pending):
    """One explicit on-site review can cover listed plans with identical hardware settings."""
    if len(pending) < 2:
        return
    common = []
    for setup, _, _, _, _ in pending:
        settings = deepcopy(setup)
        del settings['replay_plan_sha256'], settings['replay_scope']['label'], settings['replay_scope']['stretch']
        del settings['motion_limits']['trace_displacement_rad']
        common.append(settings)
    if any(settings != common[0] for settings in common[1:]):
        return  # Different hardware setups go through their own normal reviews.
    setup, _, params, _, _ = max(pending, key=lambda item: item[0]['motion_limits']['trace_displacement_rad'])
    print('One on-site review covers these exact plans with the shared gantry setup:', flush=True)
    members = {}
    for doc, _, item, _, _ in pending:
        label = item['label']
        plan = document(item['plan'])
        plan_sha = doc['replay_plan_sha256']
        limit = doc['motion_limits']['trace_displacement_rad']
        inset = plan['provenance'].get('elbow_target_inset')
        detail = f", {inset['joint']} target cap {inset['maximum_target_rad']} rad" if inset else ''
        print(f"  {label} · stretch {item['stretch']:g} · excursion {limit:g} rad{detail} · plan {plan_sha}", flush=True)
        members[plan_sha] = sha(item['contract'])
    signed = deepcopy(setup)
    runner.review_setup(signed, params['damping_command'], runner.ARM_KEYS)
    decisions = {key: value for key, value in signed.items() if value != setup[key]}
    for doc, receipt, item, config, root in pending:
        approved = dict(doc, **decisions, reviewed_together=members)
        with tempfile.TemporaryDirectory(dir=receipt.parent) as tmp:
            candidate = Path(tmp) / 'approved.json'
            write_json(candidate, approved)
            runner.execute(SimpleNamespace(**dict(item, contract=candidate), mode='check'))
        runner.save_review(receipt, approved)
        archive(root / config['notebook'], 'g1_29', receipt)


def previous_completion(entry, config, root):
    plan_hash = entry['plan_sha256']
    plan = document(root / entry['plan'])
    rows, = plan['segments'].values()
    duration = rows[-1]['time_s']
    if entry.get('completed_log'):
        verify_log(root / entry['completed_log'], plan_hash, entry['approved_sha256'], duration, 'hardware')
        return True
    archive_root = root / config['archive_root']
    for result in sorted(archive_root.glob(f'*-g1-29-trace-replay/{plan_hash}/*.hardware.*.completion.json'), reverse=True):
        evidence = document(result.with_suffix('').with_suffix('.evidence.json'))
        if evidence['draft_sha256'] != entry['draft_sha256']:
            continue
        verify_log(result.parent / evidence['archive'], plan_hash,
                   evidence['effective_contract_sha256'], duration, 'hardware')
        return True
    return False


def run_selected(args):
    config_path = args.config.resolve(strict=True)
    config = document(config_path)
    root = (config_path.parent / config['workspace']).resolve()
    if getattr(args, 'test_voice', False):
        if args.traces or args.all or args.remaining:
            raise ValueError('--test-voice takes no trace or series selection.')
        test_speaker(document(root / config['template'])['arm_sdk'])
        return
    paths = list(args.traces)
    if args.all or args.remaining:
        if paths:
            raise ValueError('Choose explicit paths or a configured series.')
        for entry in config['setups']:
            path = root / entry['source']
            if sha(path) != entry['source_sha256']:
                raise ValueError(f'Configured source has changed: {path}')
            if args.remaining and previous_completion(entry, config, root):
                print(f'{path.name}: verified prior physical completion, skipping.', flush=True)
            else:
                paths.append(path)
        if not paths:
            print('All configured gestures have a verified physical completion.', flush=True)
            return
    if not paths:
        raise ValueError('Supply a trace path or select --all.')
    batch = len(paths) > 1
    moving = args.backend == 'physical' and args.enable_motion
    if moving and not sys.stdin.isatty():
        raise ValueError('Physical motion requires the operator at an interactive PC2 terminal.')
    with ExitStack() as resources:
        hold_lock = batch and moving
        if hold_lock:
            lock = resources.enter_context((root / config['output'] / 'november-series.lock').open('a'))
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError('Another replay is using PC2. Wait for its release.') from None
            print('Checking the full rehearsal for every selected path before the first motion.', flush=True)
            pending = []
            for path in paths:
                item = run(SimpleNamespace(**vars(args), trace=path), verify_only=True)
                if item is not None:
                    pending.append(item)
            review_matching_setups(pending)
        for index, path in enumerate(paths, 1):
            if batch:
                print(f'[{index}/{len(paths)}] {path.name}', flush=True)
            run(SimpleNamespace(**vars(args), trace=path), host_lock_held=hold_lock)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='backend', required=True)
    for name in ('simulation', 'physical'):
        p = sub.add_parser(name, prog=f'replay-{name}.sh')
        formats = 'Combined trace CSV or single-segment trajectory plan JSON'
        if name == 'simulation':
            formats += ', or a measured JSONL(.gz) capture'
        p.add_argument('traces', nargs='*', metavar='TRACE', type=Path, help=formats)
        selection = p.add_mutually_exclusive_group()
        selection.add_argument('--all', action='store_true', help='Replay every configured trace in registry order')
        p.set_defaults(remaining=False)
        if name == 'physical':
            selection.add_argument('--remaining', action='store_true', help='Replay traces without a verified physical completion')
        p.add_argument('--config', type=Path, default=os.environ.get('G1_REPLAY_CONFIG', DEFAULT_CONFIG))
        options = p.add_mutually_exclusive_group()
        options.add_argument('--check', action='store_true', help='Resolve and check without running motion')
        if name == 'simulation':
            options.add_argument('--viewer', action='store_true', help='Show a measured JSONL(.gz) capture in MuJoCo')
        if name == 'physical':
            options.add_argument('--test-voice', action='store_true', help='Say one English test phrase on the robot without starting replay')
            options.add_argument('--review', action='store_true', help='Review this setup without starting motion')
            options.add_argument('--enable-motion', action='store_true', help='Start operator-controlled physical replay')
    args = parser.parse_args()
    try:
        run_selected(args)
    except (ValueError, RuntimeError, OSError, KeyError, StopIteration, EOFError, KeyboardInterrupt, subprocess.CalledProcessError, runner.EmergencyStop) as error:
        raise SystemExit(f'Replay stopped: {error}') from None


if __name__ == '__main__':
    main()
