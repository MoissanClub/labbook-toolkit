"""One G1 arm acquisition for an ordered sequence of independently bounded traces."""
import hashlib
import json
import math
import platform
from pathlib import Path
import runpy
import signal
import sys
import time
from contextlib import nullcontext

import numpy as np

import replay_unitree_g1 as runner
from g1_measurement_gate import PairedMeasurement
from g1_replay_capture import capture_replay, save_scene
from g1_measurement import measured_positions, sample_feedback
from g1_replay_session import (
    CompleteReplay, EmergencyStop, HOME_TOLERANCE, REGULAR_STANDING, HandoffTransport,
    ModeLog, PelvisTiltDiagnostics, controlled_release, phase_bounds,
    validate_motion_limits, validate_path, wait_regular,
)
from g1_replay_voice import RobotAnnouncements


class ModeRejection(RuntimeError):
    """Explain a failed check from its saved snapshot without rereading DDS."""

    def __init__(self, gesture, decision):
        fsm = decision["fsm"]
        pair = fsm["pair"]
        expected = decision["required"]
        stage = ("before starting playback" if decision["phase"] == "before_playback"
                 else "before approaching the first pose")
        if fsm["status"] == "missing" or pair is None:
            self.reason = "fsm_missing"
            detail = "No locomotion feedback received."
        elif fsm["status"] == "stale":
            self.reason = "fsm_stale"
            detail = (f"Last reading {pair[0]}/{pair[1]} was stale "
                      f"({fsm['age_s'] * 1000:.1f} ms old, limit {fsm['max_age_s'] * 1000:g} ms).")
        else:
            self.reason = "fsm_id_mismatch" if pair[0] != expected[0] else "fsm_submode_mismatch"
            age = "" if fsm["age_s"] is None else f", {fsm['age_s'] * 1000:.1f} ms old"
            detail = f"Received {pair[0]}/{pair[1]} ({fsm['status']}{age})."
        super().__init__(f"{gesture} stopped {stage}. Required FSM/submode {expected[0]}/{expected[1]}. {detail}")


def play(robot, cfg, members, home, poll, log, damp, announce, read_mode):
    keys = runner.ARM_KEYS
    member = members[0]
    motion_limits = member.contract["motion_limits"]
    positions = member.positions
    index = 0
    dq_keys = tuple(key.removesuffix(".q") + ".dq" for key in keys)
    begin = time.monotonic()
    paused_time = 0.0
    hold_target = None

    def record(event, **fields):
        log.write(json.dumps({"event": event, "segment_index": index, "label": member.label, "host_elapsed_s": time.monotonic() - begin, **fields}) + "\n")

    mode_log = ModeLog(read_mode, begin, record)

    def send(phase, target, trace_time=None):
        nonlocal hold_target
        mode_log.update(phase)
        hold_target = target.copy()
        command_started = time.monotonic() - begin
        robot.send(dict(zip(keys, target.tolist(), strict=True)))
        if mode_log.capture is not None:
            mode_log.capture.source_time = trace_time
        q, dq, sample = sample_feedback(robot, keys, dq_keys, begin)
        mode_log.target(phase, trace_time, command_started, target, sample)
        return q, dq

    def replay_clock():
        return time.monotonic() - paused_time

    def controls(stage):
        nonlocal paused_time
        key = poll()
        if key == "stop":
            raise EmergencyStop("Emergency stop requested from the keyboard.")
        if key == "complete":
            raise CompleteReplay()
        if key != "pause":
            return key

        started = time.monotonic()
        frozen = hold_target.copy() if hold_target is not None else None
        announce("Replay paused. Press P to resume, S for damping, or C to complete.")
        record("pause", phase=stage, target=frozen.tolist() if frozen is not None else None)
        while True:
            key = poll()
            if key == "stop":
                raise EmergencyStop("Emergency stop requested while paused.")
            if key == "complete":
                raise CompleteReplay()
            if key == "pause":
                paused_time += time.monotonic() - started
                announce(f"Replay resumed. Continuing {stage.replace('_', ' ')}.")
                record("resume", phase=stage, total_paused_s=paused_time)
                return ""
            if frozen is not None:
                send("pause", frozen)
            time.sleep(cfg.period_s)

    def phase(name, message):
        mode_log.update(name)
        announce(message)
        record("phase", phase=name)

    def set_motion_bounds(name, start, end, margin, velocity, acceleration):
        low, high = phase_bounds(cfg, start, end, margin)
        if name == "trace" and "trace_tracking_margin_rad" in motion_limits:
            # A larger left-arm gesture must not grant the same travel to the held right arm.
            tracking_margin = motion_limits["trace_tracking_margin_rad"]
            low = np.maximum(low, np.min(positions, axis=0) - tracking_margin)
            high = np.minimum(high, np.max(positions, axis=0) + tracking_margin)
        # The pinned SDK owns a private config copy. Its publisher, send() and
        # feedback guards read these bounds under the same lock.
        with robot.lock:
            robot.config.lower = low.tolist()
            robot.config.upper = high.tolist()
            robot.config.max_velocity = velocity
            robot.config.max_acceleration = acceleration
        record("motion_bounds", phase=name, lower_rad=low.tolist(), upper_rad=high.tolist(),
               max_velocity_rad_s=velocity, max_acceleration_rad_s2=acceleration)

    def settle(name, target):
        end = replay_clock() + 2.0
        tolerance = cfg.max_tracking_error
        if name in ("pre_replay", "between_traces"):
            tolerance = min(tolerance, motion_limits.get("trace_tracking_margin_rad", motion_limits["trace_displacement_rad"]))
        while True:
            controls(name)
            q, dq = send(name, target)
            if np.max(abs(q - target)) <= tolerance and np.max(abs(dq)) <= min(0.02, cfg.max_measured_velocity):
                return
            if replay_clock() >= end:
                raise RuntimeError(f"{name} did not settle within the reviewed position tolerance.")
            time.sleep(cfg.period_s)

    def ramp(name, initial, target):
        distance = float(np.max(abs(target - initial)))
        velocity = motion_limits["transition_velocity_rad_s"]
        acceleration = motion_limits["transition_acceleration_rad_s2"]
        set_motion_bounds(name, initial, target, cfg.max_tracking_error, velocity, acceleration)
        # Cubic smoothstep has peak speed 1.5*d/T and peak acceleration 6*d/T².
        duration = max(motion_limits["target_duration_s"], 1.5 * distance / velocity,
                       math.sqrt(6 * distance / acceleration))
        record("transition", phase=name, start_rad=initial.tolist(), target_rad=target.tolist(),
               duration_s=duration, target_duration_s=motion_limits["target_duration_s"])
        started = previous_time = replay_clock()
        elapsed = 0.0
        requested = measured = initial
        stalled_since = None
        # Keep the next request within the final settling tolerances of live feedback.
        pose_margin = motion_limits.get("trace_tracking_margin_rad", motion_limits["trace_displacement_rad"])
        lead_limit = min(cfg.max_tracking_error, pose_margin
                         if name in ("pre_replay", "between_traces") else HOME_TOLERANCE)
        while True:
            if name == "return_home_ramp":
                if poll() == "stop":
                    raise EmergencyStop("Operator stopped the return to standing home.")
            else:
                controls(name)
            now = replay_clock()
            dt = max(0.0, now - previous_time)
            previous_time = now
            if dt > cfg.command_timeout_s:
                raise RuntimeError(f"{name} command deadline missed.")
            next_elapsed = min(duration, elapsed + dt)
            u = next_elapsed / duration
            candidate = target if u == 1.0 else initial + (target - initial) * (u*u*(3-2*u))
            if np.max(abs(candidate - measured)) <= lead_limit:
                elapsed, requested = next_elapsed, candidate
                stalled_since = None
            elif stalled_since is None:
                stalled_since = now
            elif now - stalled_since >= 2.0:
                raise RuntimeError(f"{name} could not track the ramp within the reviewed tolerance.")
            measured, _ = send(name, requested)
            if elapsed == duration or distance == 0:
                record("ramp_target_sent", phase=name, elapsed_s=replay_clock() - started,
                       requested_duration_s=duration)
                break
            time.sleep(cfg.period_s)

    def checkpoint(name, target, message):
        announce(mode_log.prompt(name, message))
        record("checkpoint", phase=name, target=target.tolist())
        while controls(name) != "continue":
            send(name, target)
            time.sleep(cfg.period_s)
        record("operator_continue", phase=name)

    def validate_acquisition(initial):
        for part in members:
            validate_path(cfg, part.positions, home, acquisition=initial)

    stopped = None
    activated = False
    early_complete = False
    fault = None
    close_error = None
    previous_handler = signal.getsignal(signal.SIGTERM)

    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        mode_log.attach(robot, announce, ordered=True)
        announce("Controls: P to pause or resume. S or Control C for Damping. C to complete and return to stock control.")
        controls("readiness check")
        wait_regular(mode_log.check, controls, record, announce)
        robot.connect()
        while True:
            wait_regular(mode_log.check, controls, record, announce)
            validate_acquisition(measured_positions(robot, keys))
            announce(f"Ready for {len(members)} gestures. Arms stay under replay control between gestures. "
                     "Check the full path and return home. Press Enter to acquire arm control.")
            while mode_log.check("await_acquisition") == REGULAR_STANDING:
                if controls("readiness check") == "continue":
                    record("operator_continue", phase="acquisition")
                    break
                time.sleep(0.05)
            else:
                continue
            mode_log.before_activation()
            validate_acquisition(measured_positions(robot, keys))
            if mode_log.check("acquisition") == REGULAR_STANDING:
                record("locomotion_mode_at_acquisition", observed=REGULAR_STANDING, gesture_count=len(members),
                       policy="retain arm control until final standing-home handoff")
                break
        mode_log.update("activating")
        robot.activate()
        activated = True
        initial = robot.initial.copy()
        hold_target = initial.copy()
        record("acquired", measured=initial.tolist())
        mode_log.update("acquired")
        validate_acquisition(initial)
        try:
            for index, member in enumerate(members):
                if mode_log.capture is not None:
                    mode_log.capture.segment = index
                motion_limits = member.contract["motion_limits"]
                positions = member.positions
                bounds = member.contract["arm_sdk"]
                phase_name = "pre_replay" if index == 0 else "between_traces"
                if mode_log.check(phase_name) != REGULAR_STANDING:
                    raise ModeRejection(member.display_name, mode_log.last_decision)
                phase(phase_name, f"Moving to the first pose of {member.display_name}.")
                ramp(phase_name, measured_positions(robot, keys), positions[0])
                settle(phase_name, positions[0])
                set_motion_bounds("trace", positions[0], positions[0], motion_limits["trace_displacement_rad"],
                                  bounds["max_velocity"], bounds["max_acceleration"])
                checkpoint("ready_to_replay", positions[0],
                           f"Holding the first pose of {member.display_name}. Press Enter to replay.")
                if mode_log.check("before_playback") != REGULAR_STANDING:
                    raise ModeRejection(member.display_name, mode_log.last_decision)
                phase("replay", f"Starting {member.display_name}.")
                started = replay_clock()
                elapsed = 0.0
                while True:
                    controls("replay")
                    target = np.array([np.interp(elapsed, member.times, values) for values in positions.T])
                    send("replay", target, elapsed / member.stretch)
                    if elapsed >= member.times[-1]:
                        break
                    time.sleep(cfg.period_s)
                    elapsed = min(replay_clock() - started, member.times[-1])
                settle("replay_settle", positions[-1])
                record("segment_complete", plan_sha256=member.plan_sha256)
                if index == len(members) - 1:
                    checkpoint("ready_to_return", positions[-1], "Holding the final pose. Press Enter to return home.")
        except CompleteReplay:
            early_complete = True
            record("operator_complete")

        phase("return_home_ramp", "Moving to the reviewed standing home pose.")
        ramp("return_home_ramp", measured_positions(robot, keys), home)
        controlled_release(robot, cfg, keys, send, poll, record, announce, home)
    except CompleteReplay:
        early_complete = True
        record("operator_complete")
    except (EmergencyStop, KeyboardInterrupt) as error:
        stopped = str(error) or "Emergency stop requested by interrupt."
        announce("Emergency stop. Stopping arm replay and requesting Damping mode.")
        record("emergency_stop", reason=stopped)
    except Exception as error:
        fault = error
        if activated:
            announce("Replay fault. Stopping arm replay and requesting Damping mode.")
        fields = {}
        if isinstance(error, ModeRejection):
            fields.update(reason=error.reason, phase=mode_log.last_decision["phase"])
        record("fault", detail=str(error), sdk_context=robot.fault_context,
               last_mode_decision=mode_log.last_decision, **fields)
    finally:
        try:
            try:
                if stopped is None and fault is None:
                    announce("Closing the replay session.")
            finally:
                robot.close()
        except (Exception, KeyboardInterrupt) as error:
            close_error = str(error) or "Interrupted while releasing arm control."
            record("release_error", detail=close_error)
        try:
            if stopped is not None or ((activated or robot.writer) and (fault is not None or close_error is not None)):
                try:
                    damp()
                except Exception as error:
                    record("damping_command_failed", detail=str(error))
                    raise
                record("damping_command_completed")
        finally:
            signal.signal(signal.SIGTERM, previous_handler)
            mode_log.update(quiet=True)

    if close_error is not None:
        raise RuntimeError(close_error)
    if fault is not None:
        raise fault
    if stopped is not None:
        raise EmergencyStop(stopped)
    record("complete", early=early_complete, stock_release_requested=activated)


def shared_setup(contract):
    """Keep global SDK bounds, ownership, home, guards and handoff common."""
    from copy import deepcopy
    setup = deepcopy(contract)
    for key in ('replay_plan_sha256', 'operator_notes', 'reviewer', 'reviewed_together'):
        setup.pop(key, None)
    for key in ('stretch', 'label'):
        del setup['replay_scope'][key]
    for key in ('max_velocity', 'max_acceleration'):
        del setup['arm_sdk'][key]
    for key in ('trace_displacement_rad', 'trace_tracking_margin_rad', 'target_duration_s',
                'transition_velocity_rad_s', 'transition_acceleration_rad_s2'):
        setup['motion_limits'].pop(key, None)
    return setup


def execute(members, output, manifest, simulated):
    trace_dir = output.with_suffix('.traces')
    first = members[0]
    params = first.params
    revision = first.contract['replay_scope']['sdk_revision']
    sdk = runner.verify_checkout(params['sdk_checkout'], revision, runner.SDK_FILES)
    sys.path.insert(0, str(sdk / 'src'))
    from lerobot.robots.unitree_g1 import g1_arm_sdk
    if Path(g1_arm_sdk.__file__).resolve() != sdk / runner.SDK_FILES[0] or tuple(g1_arm_sdk.ARM_KEYS) != runner.ARM_KEYS:
        raise ValueError('Sequence requires the pinned G1 arm SDK and joint order.')
    validation = runpy.run_path(str(sdk / runner.SDK_FILES[1]))
    home = np.asarray(first.contract['replay_scope']['normal_handoff']['home_target_rad'])
    for part in members:
        cfg = validation['validate_contract'](part.contract, params['urdf'], not simulated)
        validate_path(cfg, part.positions, home)
        validate_motion_limits(cfg, part.contract['motion_limits'], part.positions)
    cfg = validation['validate_contract'](first.contract, params['urdf'], not simulated)
    measurement = None if simulated else PairedMeasurement(cfg, first.contract)
    if simulated:
        cfg.domain_id = 90 + int(manifest['sequence_sha256'][:8], 16) % 128
        class StandingSimulation(validation['SimulationTransport']):
            def _run(self, callback):
                self.sim.reset(self.sim.scatter_arm(home))
                save_scene(self.sim, trace_dir)
                super()._run(callback)
        transport = StandingSimulation(params['urdf'])
        mode = nullcontext(lambda: REGULAR_STANDING)
        keyboard = nullcontext(lambda: 'continue')
        announcements = nullcontext(print)
        damp = lambda: print('Simulation Damping event')
    else:
        from g1_replay_mode import sport_mode_reader
        transport = g1_arm_sdk.ArmSDKTransport()
        mode = sport_mode_reader(cfg)
        keyboard = runner.keyboard()
        announcements = RobotAnnouncements('the replay sequence')
        damp = runner.damping_action(first.contract, params['damping_command'])
    class ArmSDK(PelvisTiltDiagnostics, g1_arm_sdk.G1ArmSDK):
        pass
    robot = ArmSDK(cfg, transport=HandoffTransport(transport, g1_arm_sdk.WEIGHT_SLOT,
                   compact_feedback=revision == runner.TIMED_SDK_REVISION))
    joints = sorted(g1_arm_sdk.G1_29_JointIndex, key=lambda joint: joint.value)
    if [j.value for j in joints] != list(range(29)):
        raise ValueError('Expected all 29 body feedback slots in order.')
    sources = [(m.label, m.times / m.stretch, m.positions) for m in members]
    with (output.open('x', buffering=1) as log,
          capture_replay(trace_dir, measurement=measurement, urdf=params['urdf'], contracts=[m.contract for m in members],
                         keys=runner.ARM_KEYS, body_keys=[j.name+'.q' for j in joints], simulated=simulated,
                         weight_slot=g1_arm_sdk.WEIGHT_SLOT, sources=sources, event_log=output.name,
                         metadata=dict(sequence_sha256=manifest['sequence_sha256'], rehearsal=manifest.get('rehearsal'))) as capture):
        robot.transport.capture = capture
        environment = dict(python=sys.version, platform=platform.platform(), numpy=np.__version__,
                           sdk_revision=revision, host=platform.node())
        if simulated:
            import mujoco
            environment['mujoco'] = mujoco.__version__
        header = dict(event='header', measurement_id=measurement.expected['measurement_id'] if measurement else None,
                      **manifest, environment=environment, backend='simulation' if simulated else 'hardware',
                      joint_order=runner.ARM_KEYS, body_joint_order=[j.name+'.q' for j in joints],
                      urdf_sha256=first.contract['urdf_sha256'], source_clock='source_time_s',
                      position_stream='published_observed', effective_domain_id=cfg.domain_id)
        log.write(json.dumps(header)+'\n')
        with keyboard as poll, mode as read_mode, announcements as announce:
            play(robot, cfg, members, home, poll, log, damp, announce, read_mode)


def verify_capture(path, sequence_sha, backend):
    """Return the ordered, settled members of a normally released session."""
    import gzip
    with gzip.open(path, 'rt') as stream:
        header = json.loads(next(stream))
        if header['sequence_sha256'] != sequence_sha or header['backend'] != backend:
            raise ValueError('Sequence capture has a different identity or backend.')
        spec = header['spec']
        if hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest() != sequence_sha:
            raise ValueError('Sequence capture manifest has changed.')
        parts = spec['segments']
        completed = []
        acquired = releases = transitions = samples = returns = 0
        started = set()
        ends = {}
        last = header
        for line in stream:
            last = json.loads(line)
            event = last['event']
            index = last['segment_index']
            if not 0 <= index < len(parts):
                raise ValueError('Sequence capture has an invalid segment index.')
            if event == 'acquired':
                acquired += 1
            elif event == 'transition' and last['phase'] == 'return_home_ramp':
                returns += 1
            elif event == 'transition' and last['phase'] == 'between_traces':
                transitions += 1
                if index != transitions or last['target_rad'] != parts[index]['first_rad']:
                    raise ValueError('Inter-trace transition differs from the next first pose.')
            elif event in ('sample', 'control_target'):
                paired = backend == 'hardware' and bool(header.get('measurement_id'))
                if paired != (event == 'control_target') or (paired and len(last['target']) != 14):
                    raise ValueError('Wrong controller record format.')
                if not paired and any(len(last[key]) != 29 for key in ('body_measured_rad','body_measured_velocity_rad_s',
                                                        'body_estimated_torque_nm')):
                    raise ValueError('Incomplete whole-body sample.')
                samples += 1
                if last['phase'] == 'replay':
                    if releases or returns or index != len(completed):
                        raise ValueError('Playback outside the active sequence member.')
                    if index not in started:
                        if last['trace_time_s'] != 0 or last['target'] != parts[index]['first_rad']:
                            raise ValueError('Sequence playback missed the first frame.')
                        started.add(index)
                    ends[index] = last['trace_time_s']
            elif event == 'segment_complete':
                if (index != len(completed) or last['plan_sha256'] != parts[index]['plan_sha256'] or
                        not math.isclose(ends.get(index, -1), parts[index]['duration_s'], rel_tol=0, abs_tol=1e-9)):
                    raise ValueError('Incomplete or out-of-order sequence member.')
                completed.append(parts[index])
            elif event == 'normal_release_complete' and last['final_weight'] == 0:
                releases += 1
        if last['event'] != 'complete' or acquired != 1 or releases != 1 or returns != 1 or not samples:
            raise ValueError('Sequence did not complete a single acquisition and normal handback.')
        if not last['early'] and (len(completed) != len(parts) or transitions != len(parts)-1):
            raise ValueError('Sequence did not reach all planned endpoints.')
        return completed, last['early']
