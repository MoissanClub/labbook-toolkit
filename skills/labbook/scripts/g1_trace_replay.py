"""Resolve a G1 trace by content and use the existing single-segment replay engine."""
import argparse
from contextlib import ExitStack, nullcontext
from copy import deepcopy
from datetime import date
import fcntl
import getpass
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
from g1_replay_rates import derivatives, peak_rates, show_peaks
from g1_replay_review import confirm
from g1_replay_voice import RobotAnnouncements, test_speaker
import replay_unitree_g1 as runner
import g1_replay_sequence as sequence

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
    data = document(plan)
    times, _, points = runner.check_plan(data, label, root / config['urdf'])
    template = document(root / config['template'])
    if template['reviewed'] is not False or template['emergency_damping']['reviewed'] is not False:
        raise ValueError('Expected an unsigned setup template.')
    velocity, acceleration = derivatives(times, points)
    arm = template['arm_sdk']
    stretch = max(template['replay_scope']['stretch'], math.ceil(abs(velocity).max() / arm['max_velocity']),
                  math.ceil(math.sqrt(abs(acceleration).max() / arm['max_acceleration'])))
    default_stretch = template['replay_scope']['stretch']
    if stretch > default_stretch:
        show_peaks(label, default_stretch, peak_rates(times, points, runner.ARM_KEYS, root / config['urdf'],
                                                      default_stretch, arm, data['provenance'].get('source_start_time_s', 0.0)))
        print(f'Using stretch {stretch} to fit current limits. To select the original timing, '
              f'use --stretch {default_stretch:g} --review-rates NEW_DIRECTORY.')
    template['replay_scope'].update(label=label, stretch=float(stretch))
    template['operator_notes'] = 'New trace using the configured gantry setup. Confirm its swept path and payload at review.'
    template['replay_plan_sha256'] = sha(plan)
    draft = folder / 'draft.json'
    write_json(draft, template)
    return plan, draft, {}


class RateLimitExceeded(ValueError):
    pass


def review_rates(paths, config, root, args):
    """Stage the whole selection, then publish a new registry after all decisions succeed."""
    destination = args.review_rates.resolve()
    if destination.exists():
        raise ValueError(f'Choose a new directory for the rate review: {destination}')
    variant = deepcopy(config)
    variant['workspace'] = os.path.relpath(root, destination)
    variant['setups'] = []
    work = root / config['output'] / 'trace-replay'
    work.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        staged = Path(temp) / 'review'
        staged.mkdir()
        for path in paths:
            path = path.resolve(strict=True)
            plan, base, entry = source_setup(path, config, root, work)
            data, draft = document(plan), document(base)
            label, = data['segments']
            digest = sha(plan)
            if (draft.get('reviewed') is not False or draft['replay_plan_sha256'] != digest
                    or draft['replay_scope']['label'] != label):
                raise ValueError('Expected a matching unsigned draft for rate review.')
            stretch = args.stretch if args.stretch is not None else draft['replay_scope']['stretch']
            urdf = root / config['urdf']
            times, _, positions = runner.check_plan(data, label, urdf)
            limits = draft['arm_sdk']
            peaks = peak_rates(times, positions, runner.ARM_KEYS, urdf, stretch, limits,
                               data['provenance'].get('source_start_time_s', 0.0))
            show_peaks(label, stretch, peaks)
            exceptions = [p for p in peaks if abs(p['value']) > p['limit']]
            if exceptions:
                if not sys.stdin.isatty():
                    raise ValueError('Rate exceptions need an operator in an interactive terminal.')
                confirm('Set the exceeded arm command limits to the displayed peak magnitudes for this plan and stretch?')
                for peak in exceptions:
                    limits[peak['field']] = math.nextafter(abs(peak['value']), math.inf)
            draft['replay_scope']['stretch'] = stretch
            filename = digest + '.draft.json'
            write_json(staged / filename, draft)
            source = entry.get('source', os.path.relpath(path, root))
            reviewed_entry = dict(
                source=source, source_sha256=data['provenance']['trace_sha256'],
                plan=os.path.relpath(plan, root), plan_sha256=digest,
                draft=os.path.relpath(destination / filename, root), draft_sha256=sha(staged / filename),
                rate_review=dict(base_draft_sha256=sha(base), stretch=stretch, peaks=peaks,
                                 decision='accepted' if exceptions else 'within_limits',
                                 operator=getpass.getuser() if exceptions else None,
                                 report_sha256=sha(TOOLS / 'g1_replay_rates.py')),
            )
            if reviewed_entry['draft_sha256'] == entry.get('draft_sha256'):
                for key in ('completed_log', 'approved_receipt', 'approved_sha256', 'rehearsal_log', 'rehearsal_record'):
                    if key in entry:
                        reviewed_entry[key] = entry[key]
            variant['setups'].append(reviewed_entry)
        write_json(staged / 'replay.json', variant)
        staged.rename(destination)
    print(f'Rate review saved to {destination / "replay.json"}. Rehearse this configuration in MuJoCo.')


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
            if last['event'] in ('sample', 'control_target'):
                paired = backend == 'hardware' and bool(header.get('measurement_id'))
                if paired != (last['event'] == 'control_target') or (paired and len(last['target']) != 14):
                    raise ValueError('Wrong controller record format.')
                if not paired and any(len(last[k]) != 29 for k in ('body_measured_rad', 'body_measured_velocity_rad_s', 'body_estimated_torque_nm')):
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
    verify_log(log, plan_hash, actual, duration)
    return log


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


def rehearsal_reference(log, root):
    """Identify the verified log and any matching scene, including legacy log-only runs."""
    base = log.with_suffix("") if log.suffix == ".gz" else log
    directory = base.with_suffix(".traces")
    result = dict(log=os.path.relpath(log, root), log_sha256=sha(log), scene=None)
    manifest = directory / "trace_manifest.json"
    if manifest.is_file():
        data = document(manifest)
        if data["status"] != "closed" or data["backend"] != "arm_sdk_rehearsal":
            raise ValueError("Rehearsal measurement bundle did not close normally.")
        for name in ("scene.json", "scene.mjb"):
            if sha(directory / name) != data["sha256"][name]:
                raise ValueError("Rehearsal scene checksum mismatch.")
        result["scene"] = dict(manifest=os.path.relpath(manifest, root), sha256=sha(manifest))
    return result


def replay_engines(config):
    engines = dict(config["runner_sha256"])
    for name in ("g1_measurement_gate.py", "g1_measurement.py", "g1_replay_monitor.py", "g1_replay_capture.py", "trace_bundle.py",
                 "replay_core.py", "embodiment_profile.py"):
        engines.setdefault(name, sha(TOOLS / name))
    return engines


def archive_measurements(log, directory):
    source = log.with_suffix(".traces")
    dest = directory / source.name
    if not source.is_dir() or source.resolve() == dest.resolve():
        return
    shutil.copytree(source, dest)
    for item in source.iterdir():
        if sha(item) != sha(dest / item.name):
            raise OSError(f"Measurement archive mismatch: {item.name}")
    print(f"Saved measurements {dest}", flush=True)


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
        archive_measurements(log, directory)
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
    # Include the monitor in rehearsal identity and archived sources, even for
    # older configs. An explicitly pinned monitor was verified in the loop above.
    config['runner_sha256'] = replay_engines(config)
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
    requested = getattr(args, 'stretch', None)
    stretch = scope['stretch'] if requested is None else requested
    print(f"{label} · {len(data['segments'][label])} frames · {duration*stretch:.2f} s playback "
          f"· stretch {stretch:g}\nPlan {plan_hash}", flush=True)
    params = dict(label=label, plan=plan, contract=draft, stage='replay', stretch=scope['stretch'],
                  sdk_checkout=root / config['sdk'], urdf=root / config['urdf'], home_position=root / config['home'],
                  damping_command=root / config['damping'])
    times, _, positions = runner.check_plan(data, label, params['urdf'])
    peaks = peak_rates(times, positions, runner.ARM_KEYS, params['urdf'], stretch, setup['arm_sdk'],
                       data['provenance'].get('source_start_time_s', 0.0))
    exceeded = any(abs(p['value']) > p['limit'] for p in peaks)
    if exceeded or requested is not None:
        show_peaks(label, stretch, peaks)
    if exceeded:
        raise RateLimitExceeded(f'Planned command rates exceed this setup. To review the peaks offline, use '
                         f'replay-physical.sh with the same trace selection and --stretch {stretch:g} '
                         '--review-rates NEW_DIRECTORY.')
    if requested is not None:
        print('Rate preview passed. Live readiness pending.')
        return
    if args.backend == 'simulation' and args.check:
        print('Plan resolved. Simulation did not start.')
        return
    receipt = cache / 'approved.json'
    if not receipt.exists() and 'approved_receipt' in entry:
        receipt = root / entry['approved_receipt']
        if sha(receipt) != entry['approved_sha256']:
            raise ValueError('Registered review has changed.')
    archive_root = root / config['archive_root']/(date.today().isoformat()+'-g1-29-trace-replay')/plan_hash
    if args.backend == 'physical':
        review = entry.get('rate_review', {})
        if review.get('decision') == 'accepted' and (args.check or not receipt.is_file()):
            print('Accepted command-rate exception compared with the previous setup:')
            show_peaks(label, stretch, review['peaks'])
        rehearsal_log = verify_rehearsal(entry, cache, root, draft, plan_hash, duration)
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
        if not args.enable_motion and not getattr(args, 'sequence_member', False):
            return
        if args.enable_motion:
            if not sys.stdin.isatty():
                raise ValueError('Use an interactive PC2 terminal for motion.')
            if not getattr(args, 'sequence_member', False):
                print('Confirm gantry support, clearance for the full path and the independent stop before acquisition.', flush=True)
    if getattr(args, 'sequence_member', False):
        import numpy as np
        if args.backend == 'simulation':
            try:
                verify_rehearsal(entry, cache, root, draft, plan_hash, duration)
            except ValueError:
                run(SimpleNamespace(**dict(vars(args), sequence_member=False)), host_lock_held=True)
                verify_rehearsal(entry, cache, root, draft, plan_hash, duration)
        display_name = trace.stem if label == 'trace-' + input_sha[:16] else label
        return SimpleNamespace(label=label, display_name=display_name, positions=np.asarray(positions), times=np.asarray(times)*stretch,
                               stretch=stretch, duration=duration, params=params, draft=draft, source=trace,
                               source_sha=data['provenance']['trace_sha256'], contract=document(params['contract']),
                               plan_sha256=plan_hash)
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
                    runner.execute(SimpleNamespace(**params, mode='execute', output=log,
                                                   rehearsal=rehearsal_reference(rehearsal_log, root)))
        finally:
            if log.is_file():
                archive_path = persist(log, archive_root)
                record = dict(backend=args.backend, trace_path=str(trace), source_sha256=data['provenance'].get('trace_sha256'),
                              input_sha256=input_sha, plan_sha256=plan_hash, draft_sha256=sha(draft),
                              effective_contract_sha256=sha(params['contract']), plan_file='plan.json',
                              home_sha256=sha(params['home_position']), runner_sha256=config['runner_sha256'],
                              launcher_sha256=launcher_sha, sdk_revision=scope['sdk_revision'],
                              archive=archive_path.name, raw_sha256=sha(log))
                manifest = archive_root / log.with_suffix('.traces').name / 'trace_manifest.json'
                if manifest.is_file():
                    record.update(measurement_manifest=str(manifest.relative_to(archive_root)),
                                  measurement_manifest_sha256=sha(manifest))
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
        log_backend = 'hardware' if args.backend == 'physical' else 'simulation'
        count = verify_log(archive_path, plan_hash, sha(params['contract']), duration, log_backend)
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
            print(f'Controller completed {count} targets and normal release. Independent measurement review pending.', flush=True)


def review_matching_setups(pending):
    """Group rehearsed drafts by the settings covered by the shared hardware questions."""
    groups = {}
    seen_receipts = set()
    for item in pending:
        setup, receipt, _, _, _ = item
        if receipt in seen_receipts:
            continue
        seen_receipts.add(receipt)
        common = deepcopy(setup)
        # Every omitted field is shown separately for every member of the group.
        del common['replay_plan_sha256'], common['replay_scope']['label'], common['replay_scope']['stretch']
        del common['arm_sdk']['max_velocity'], common['arm_sdk']['max_acceleration']
        del common['motion_limits']['trace_displacement_rad']
        common.pop('operator_notes', None)
        groups.setdefault(json.dumps(common, sort_keys=True), []).append(item)

    for group in groups.values():
        if len(group) > 1:
            review_group(group)


def review_group(group):
    setup, _, params, _, _ = group[0]
    members = {}
    rows = ['Settings for each gesture covered by this review:']
    notes = {}
    for doc, _, item, _, _ in group:
        label = item['label']
        plan = document(item['plan'])
        plan_sha = doc['replay_plan_sha256']
        members[plan_sha] = sha(item['contract'])
        arm = doc['arm_sdk']
        inset = plan['provenance'].get('elbow_target_inset')
        detail = f", {inset['joint']} target cap {inset['maximum_target_rad']} rad" if inset else ''
        rows.append(f"  {label} · stretch {item['stretch']:g} · speed {arm['max_velocity']:.9g} rad/s"
                    f" · acceleration {arm['max_acceleration']:.9g} rad/s²"
                    f" · excursion {doc['motion_limits']['trace_displacement_rad']:g} rad{detail} · plan {plan_sha}")
        if doc.get('operator_notes'):
            notes.setdefault(doc['operator_notes'], []).append(label)
    for note, labels in notes.items():
        rows.append(f"{', '.join(labels)} · {note}")

    # The pinned questionnaire shows one trace's numeric settings. Identify that row
    # and include the full list immediately before the question approving arm settings.
    display = deepcopy(setup)
    display['replay_scope']['label'] += ' (first gesture in this group)'
    display['operator_notes'] = '\n'.join(rows + ['Approving the arm settings covers each listed gesture at its own limits.'])
    print(f'One shared hardware review for {len(group)} gestures.', flush=True)
    signed = deepcopy(display)
    runner.review_setup(signed, params['damping_command'], runner.ARM_KEYS)
    decisions = {key: value for key, value in signed.items() if value != display[key]}
    checked = []
    for doc, receipt, item, config, root in group:
        approved = dict(doc, **decisions, reviewed_together=members)
        verify_review_settings(doc, approved)
        with tempfile.TemporaryDirectory(dir=receipt.parent) as tmp:
            candidate = Path(tmp) / 'approved.json'
            write_json(candidate, approved)
            runner.execute(SimpleNamespace(**dict(item, contract=candidate), mode='check'))
        checked.append((receipt, approved, root / config['notebook']))
    for receipt, approved, notebook in checked:
        runner.save_review(receipt, approved)
        archive(notebook, 'g1_29', receipt)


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
    for record in archive_root.glob(f'*-g1-29-trace-replay/{plan_hash}/*.sequence-completion.json'):
        receipt = document(record)
        if receipt['draft_sha256'] != entry['draft_sha256']:
            continue
        capture = (record.parent / receipt['archive']).resolve(strict=True)
        if sha(capture) != receipt['archive_sha256']:
            raise ValueError('Archived sequence capture differs from completion receipt.')
        done, _ = sequence.verify_capture(capture, receipt['sequence_sha256'], 'hardware')
        if any(m['plan_sha256'] == plan_hash and m['draft_sha256'] == entry['draft_sha256'] for m in done):
            return True
    return False


def play_sequence(members, config, root, simulated, *, check_only=False):
    common = sequence.shared_setup(members[0].contract)
    if any(sequence.shared_setup(part.contract) != common for part in members[1:]):
        raise ValueError('Continuous replay requires a common robot, setup, guards, ramp and standing home.')
    descriptors = [dict(label=m.label, source_sha256=m.source_sha, plan_sha256=m.plan_sha256,
                        draft_sha256=sha(m.draft), stretch=m.stretch, first_rad=m.positions[0].tolist(),
                        duration_s=m.duration) for m in members]
    engines = replay_engines(config)
    spec = dict(segments=descriptors, runner_sha256=engines,
                sequence_engine_sha256=sha(TOOLS/'g1_replay_sequence.py'),
                launcher_sha256=sha(Path(__file__)), home_sha256=sha(members[0].params['home_position']),
                policy='one acquisition; bounded ramp to next first pose; final standing-home handoff')
    identity = hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()
    store = root / config['archive_root'] / 'g1-replay-sequences' / identity
    if not check_only:
        store.mkdir(parents=True, exist_ok=True)
    receipt = store / 'rehearsal.json'
    if not simulated:
        if not receipt.is_file() or not document(receipt).get('passed'):
            raise ValueError('Rehearse this exact ordered selection with replay-simulation.sh using the same paths '
                             'or --remaining and configuration before continuous physical motion.')
        result = document(receipt)
        reference = store / result['archive']
        if sha(reference) != result['archive_sha256'] or sequence.verify_capture(reference, identity, 'simulation')[1]:
            raise ValueError('Matching sequence rehearsal did not pass verification.')
        if check_only:
            print('Continuous sequence and hardware contracts passed offline checks. Live readiness pending.')
            return
    else:
        write_json(receipt, dict(passed=False))
    # Preserve the control code and inputs needed to reconstruct this series from its archive.
    sources = {name: TOOLS / name for name in (*engines, 'g1_replay_sequence.py',
               'g1_trace_replay.py', 'g1_replay_voice.py', 'g1_replay_rates.py')}
    sources['robot.urdf'] = members[0].params['urdf']
    for m in members:
        sources[sha(m.source) + m.source.suffix.lower()] = m.source
    for name, path in sources.items():
        dest = store / name
        if not dest.exists():
            with tempfile.NamedTemporaryFile(dir=store) as temp:
                with path.open('rb') as src:
                    shutil.copyfileobj(src, temp)
                temp.flush()
                os.link(temp.name, dest)
        if sha(dest) != sha(path):
            raise ValueError(f'Sequence source snapshot mismatch: {name}')
    manifest = dict(spec=spec, sequence_sha256=identity, plans=[document(m.params['plan']) for m in members],
                    contracts=[m.contract for m in members], home=document(members[0].params['home_position']))
    if not simulated:
        manifest['rehearsal'] = rehearsal_reference(reference, root)
    tag = 'simulation' if simulated else 'hardware'
    stamp = time.time_ns()
    log = root / config['output'] / f'sequence.{tag}.{stamp}.jsonl'
    print('Continuous sequence: ' + ' → '.join(m.display_name for m in members)
          + '. Arms stay under replay control between gestures. Final return is to standing home.', flush=True)
    try:
        sequence.execute(members, log, manifest, simulated)
    finally:
        if log.exists():
            capture = persist(log, store)
            print(f'Saved {capture}', flush=True)
    completed, early = sequence.verify_capture(capture, identity, tag)
    archive_hash = sha(capture)
    if simulated:
        write_json(receipt, dict(passed=not early, archive=capture.name, archive_sha256=archive_hash))
    else:
        for part in completed:
            folder = root / config['archive_root'] / (date.today().isoformat()+'-g1-29-trace-replay') / part['plan_sha256']
            folder.mkdir(parents=True, exist_ok=True)
            write_json(folder / f'{identity}.{stamp}.sequence-completion.json',
                       dict(sequence_sha256=identity, draft_sha256=part['draft_sha256'],
                            archive=os.path.relpath(capture, folder), archive_sha256=archive_hash))
    if early:
        raise ValueError('Sequence ended early after normal handback.')
    print(f'{len(completed)} gestures completed with one final release.', flush=True)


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
            expected = entry['plan_sha256'] if path.suffix.lower() == '.json' else entry['source_sha256']
            if sha(path) != expected:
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
    if getattr(args, 'review_rates', None):
        return review_rates(paths, config, root, args)
    batch = len(paths) > 1
    moving = args.backend == 'physical' and args.enable_motion
    simulate_sequence = (batch and args.backend == 'simulation' and not args.check
                         and not any(p.name.lower().endswith(('.jsonl', '.jsonl.gz')) for p in paths))
    check_sequence = (batch and args.backend == 'physical' and getattr(args, 'check', False)
                      and getattr(args, 'stretch', None) is None)
    continuous = batch and (moving or simulate_sequence or check_sequence)
    if moving and not sys.stdin.isatty():
        raise ValueError('Physical motion requires the operator at an interactive PC2 terminal.')
    with ExitStack() as resources:
        hold_lock = (continuous and not check_sequence) or (batch and getattr(args, 'review', False))
        if hold_lock:
            lock = resources.enter_context((root / config['output'] / 'november-series.lock').open('a'))
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError('Another replay is using PC2. Wait for its release.') from None
        if hold_lock and args.backend == 'physical':
            print('Checking the full rehearsal for each selected gesture before setup review.', flush=True)
            pending = []
            for path in paths:
                item = run(SimpleNamespace(**vars(args), trace=path), verify_only=True)
                if item is not None:
                    pending.append(item)
            review_matching_setups(pending)
        if continuous:
            members = [run(SimpleNamespace(**vars(args), trace=path, sequence_member=True), host_lock_held=True)
                       for path in paths]
            return play_sequence(members, config, root, simulate_sequence, check_only=check_sequence)
        failed_checks = []
        for index, path in enumerate(paths, 1):
            if batch:
                print(f'[{index}/{len(paths)}] {path.name}', flush=True)
            try:
                run(SimpleNamespace(**vars(args), trace=path), host_lock_held=hold_lock)
            except RateLimitExceeded:
                if not getattr(args, 'check', False) or not batch:
                    raise
                failed_checks.append(path.name)
        if failed_checks:
            raise RateLimitExceeded('Rate review required for ' + ', '.join(failed_checks)
                                    + '. Use replay-physical.sh with --review-rates NEW_DIRECTORY and the same timing.')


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
        selection.add_argument('--remaining', action='store_true', help='Replay traces without a verified physical completion')
        p.add_argument('--config', type=Path, default=os.environ.get('G1_REPLAY_CONFIG', DEFAULT_CONFIG))
        p.add_argument('--stretch', type=float, help='Proposed duration multiplier for offline rate preview or review')
        options = p.add_mutually_exclusive_group()
        options.add_argument('--check', action='store_true', help='Resolve and check without running motion')
        if name == 'simulation':
            options.add_argument('--viewer', action='store_true', help='Show a measured JSONL(.gz) capture in MuJoCo')
        if name == 'physical':
            options.add_argument('--review-rates', metavar='NEW_DIRECTORY', type=Path,
                                 help='Review planned peak rates offline and save a separate replay configuration')
            options.add_argument('--test-voice', action='store_true', help='Say one English test phrase on the robot without starting replay')
            options.add_argument('--review', action='store_true', help='Review this setup without starting motion')
            options.add_argument('--enable-motion', action='store_true', help='Start operator-controlled physical replay')
    args = parser.parse_args()
    if args.stretch is not None and not (args.check or getattr(args, 'review_rates', None)):
        parser.error('--stretch selects a proposed speed with --check or --review-rates')
    if args.stretch is not None and (not math.isfinite(args.stretch) or args.stretch < 1):
        parser.error('--stretch must be finite and at least one')
    try:
        run_selected(args)
    except (ValueError, RuntimeError, OSError, KeyError, StopIteration, EOFError, KeyboardInterrupt, subprocess.CalledProcessError, runner.EmergencyStop) as error:
        raise SystemExit(f'Replay stopped: {error}') from None


if __name__ == '__main__':
    main()
