#!/usr/bin/env python3
"""Replay timestamped joint targets directly in MuJoCo."""

import argparse
import csv
import json
import math
import re
import shlex
import sys
import time
from contextlib import nullcontext
from pathlib import Path
from uuid import uuid4

from trace_bundle import open_trace_bundle, save_mujoco_scene

from embodiment_profile import load_profile, verify_trajectory_gates
from replay_core import ReplayTrajectory, load_reference, load_trace, model_name



def resolve_joints(mujoco, model, columns, mapping):
    if not isinstance(mapping, dict) or set(mapping) - set(columns):
        raise ValueError("Joint map must map trace column names to MuJoCo joint names.")
    joints = []
    for column in columns:
        name = mapping.get(column, column)
        if not isinstance(name, str) or not name:
            raise ValueError(f"Invalid joint mapping for {column}.")
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0 and column not in mapping:
            name = model_name(column)
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise ValueError(f"No model joint for {column!r}. Supply --joint-map.")
        scalar_joint_types = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
        if int(model.jnt_type[joint_id]) not in scalar_joint_types:
            raise ValueError(f"{name!r} must be a scalar hinge or slide joint.")
        if joint_id in joints:
            raise ValueError(f"Multiple trace columns resolve to {name!r}.")
        joints.append(joint_id)
    return joints


def position_actuators(mujoco, model, joints, motor_gains):
    actuators = []
    for joint in joints:
        matches = [
            i for i in range(model.nu)
            if model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT
            and model.actuator_trnid[i, 0] == joint
        ]
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint)
        if len(matches) != 1:
            raise ValueError(f"{name} needs exactly one directly coupled actuator.")
        actuator = matches[0]
        gear = float(model.actuator_gear[actuator, 0])
        gain = float(model.actuator_gainprm[actuator, 0])
        bias = model.actuator_biasprm[actuator, :3]
        fixed = model.actuator_gaintype[actuator] == mujoco.mjtGain.mjGAIN_FIXED
        stateless = model.actuator_dyntype[actuator] == mujoco.mjtDyn.mjDYN_NONE
        bias_type = model.actuator_biastype[actuator]
        position_servo = (
            fixed and stateless and bool(gear) and gain > 0
            and bias_type == mujoco.mjtBias.mjBIAS_AFFINE
            and bias[0] == 0 and math.isclose(bias[1], -gain) and bias[2] <= 0
        )
        if not position_servo:
            if (
                motor_gains is None or not fixed or not stateless or gear != 1 or gain != 1
                or bias_type != mujoco.mjtBias.mjBIAS_NONE
                or not model.actuator_ctrllimited[actuator]
            ):
                raise ValueError(f"{name} needs a position servo or a bounded unit-gear motor with --motor-gains.")
            kp, kv = motor_gains
            low, high = model.actuator_ctrlrange[actuator]
            if model.actuator_forcelimited[actuator]:
                old_low, old_high = model.actuator_forcerange[actuator]
                low, high = max(low, old_low), min(high, old_high)
            if not low <= 0 <= high or low >= high:
                raise ValueError(f"Invalid motor force limits for {name}.")
            model.actuator_forcerange[actuator] = (low, high)
            model.actuator_forcelimited[actuator] = True
            model.actuator_ctrllimited[actuator] = False
            model.actuator_gainprm[actuator, 0] = kp
            model.actuator_biastype[actuator] = mujoco.mjtBias.mjBIAS_AFFINE
            model.actuator_biasprm[actuator, :3] = (0, -kp, -kv)
        actuators.append((actuator, gear))
    return actuators


def physics_step(mujoco, model, data, end):
    timestep = float(model.opt.timestep)
    try:
        while end - data.time > 1e-12:
            before = float(data.time)
            model.opt.timestep = min(timestep, end - before)
            mujoco.mj_step(model, data)
            if not math.isclose(data.time, before + model.opt.timestep, rel_tol=0, abs_tol=1e-12):
                raise RuntimeError("MuJoCo reset or failed to advance during replay.")
    finally:
        model.opt.timestep = timestep


def apply_targets(data, controls, positions, *, command=None, phase=None, source_sequence=None):
    values = tuple(positions)
    for (actuator, gear), position in zip(controls, values, strict=True):
        data.ctrl[actuator] = gear * position
    if command:
        command(phase, values, source_sequence)


def transition(mujoco, model, data, joints, controls, target, args, view, *, capture=None, name=None, command=None):
    """Move the position targets with a speed-limited, smooth ramp and check settling."""
    qadr = model.jnt_qposadr[joints]
    vadr = model.jnt_dofadr[joints]
    origin = tuple(data.qpos[qadr])
    distance = max(abs(end - start) for start, end in zip(origin, target))
    # The derivative of the quintic reaches 1.875 at its midpoint.
    duration = 1.875 * distance / args.transition_speed
    started = float(data.time)
    frame_period = min(1 / 60, float(model.opt.timestep))
    wall_start = time.monotonic()
    next_display = 0.0

    while True:
        elapsed = float(data.time) - started
        if capture:
            capture(name, applied=[float(data.ctrl[a]) / gear for a, gear in controls])
        ramp_done = elapsed >= duration - 1e-12
        position_error = max(abs(actual - desired) for actual, desired in zip(data.qpos[qadr], target))
        velocity = max(abs(value) for value in data.qvel[vadr])
        settled = ramp_done and position_error <= args.transition_tolerance and velocity <= args.transition_velocity_tolerance
        if settled or elapsed >= duration + args.settle_timeout - 1e-12:
            apply_targets(data, controls, target, command=command, phase=name)
            return {
                "settled": bool(settled),
                "duration_s": elapsed,
                "start": [float(value) for value in origin],
                "target": [float(value) for value in target],
                "measured_end": data.qpos[qadr].tolist(),
                "max_abs_position_error": float(position_error),
                "max_abs_velocity": float(velocity),
            }

        boundary = duration if not ramp_done else duration + args.settle_timeout
        step = min(frame_period, boundary - elapsed)
        phase = min(1.0, (elapsed + step) / duration) if not ramp_done else 1.0
        weight = phase**3 * (10 + phase * (-15 + 6 * phase))
        active_view = view is not None and view.is_running()
        with view.lock() if active_view else nullcontext():
            apply_targets(data, controls, (start + weight * (end - start) for start, end in zip(origin, target)),
                          command=command, phase=name)
            physics_step(mujoco, model, data, started + elapsed + step)
        if active_view and elapsed >= next_display:
            view.sync()
            next_display = elapsed + 1 / 60
            delay = wall_start + (elapsed + step) / args.speed - time.monotonic()
            while delay > 0 and view.is_running():
                time.sleep(min(delay, 0.05))
                delay = wall_start + (elapsed + step) / args.speed - time.monotonic()


def replay(mujoco, model, data, addresses, frames, controls, view=None, speed=1.0,
           *, stretch=1.0, control_period=None, capture=None, command=None):
    started = time.monotonic()
    simulation_start = float(data.time)
    trajectory = ReplayTrajectory(frames, stretch=stretch)
    tick = 0
    results = []
    for index, (timestamp, _) in enumerate(frames):
        elapsed = trajectory.times[index]
        positions = trajectory.target_at(elapsed, interpolate=control_period is not None)
        if view is not None:
            delay = started + elapsed / speed - time.monotonic()
            while delay > 0 and view.is_running():
                time.sleep(min(delay, 0.05))
                delay = started + elapsed / speed - time.monotonic()
            if not view.is_running():
                break
        with view.lock() if view is not None else nullcontext():
            if controls is None:
                data.qpos[addresses] = positions
                data.time = elapsed
                mujoco.mj_forward(model, data)
            else:
                # Advance to every publisher tick, holding the last commanded
                # target between ticks. Source frames remain observation points.
                if control_period is not None:
                    while tick * control_period < elapsed - 1e-12:
                        command_time = tick * control_period
                        physics_step(mujoco, model, data, simulation_start + command_time)
                        apply_targets(data, controls, trajectory.target_at(command_time), command=command, phase="replay")
                        tick += 1
                physics_step(mujoco, model, data, simulation_start + elapsed)
            if capture:
                held = [float(data.ctrl[actuator]) / gear for actuator, gear in controls] if controls is not None else None
                capture("replay", timestamp, positions, held)
            if controls is not None:
                aligned_tick = control_period is not None and abs(tick * control_period - elapsed) <= 1e-12
                if control_period is None or aligned_tick or index == len(frames) - 1:
                    apply_targets(data, controls, positions, command=command, phase="replay", source_sequence=index)
                    if aligned_tick:
                        tick += 1
            measured = tuple(float(value) for value in data.qpos[addresses])
            if not all(math.isfinite(value) for value in measured):
                raise RuntimeError("MuJoCo produced non-finite joint positions.")
            results.append((timestamp, elapsed, *positions, *measured))
        if view is not None:
            view.sync()
    return results


def run_phases(mujoco, model, data, joints, addresses, frames, controls, args, view, capture=None, command=None):
    phases = {}
    timing = {"stretch": args.stretch, "control_period": args.control_period, "capture": capture, "command": command}
    if controls is None or args.no_transitions:
        return replay(mujoco, model, data, addresses, frames, controls, view, args.speed, **timing), phases

    original = tuple(data.qpos[addresses])
    phases["speed_limit"] = args.transition_speed
    phases["position_tolerance"] = args.transition_tolerance
    phases["velocity_tolerance"] = args.transition_velocity_tolerance
    phases["pre_replay"] = transition(mujoco, model, data, joints, controls, frames[0][1], args, view, capture=capture, name="pre_replay", command=command)
    results = []
    if phases["pre_replay"]["settled"]:
        results = replay(mujoco, model, data, addresses, frames, controls, view, args.speed, **timing)
    phases["post_replay"] = transition(mujoco, model, data, joints, controls, original, args, view, capture=capture, name="post_replay", command=command)
    return results, phases


def summarize(columns, results, frame_count, tolerance, mode, reference=None):
    per_joint = {}
    for index, name in enumerate(columns):
        errors = [
            row[2 + len(columns) + index] - (reference[i][index] if reference is not None else row[2 + index])
            for i, row in enumerate(results)
        ]
        if errors:
            peak = max(range(len(errors)), key=lambda i: abs(errors[i]))
            per_joint[name] = {
                "max_abs_error": abs(errors[peak]),
                "peak_error_time_s": results[peak][0],
                "signed_error_at_peak": errors[peak],
                "rmse": math.hypot(*errors) / math.sqrt(len(errors)),
            }
    complete = len(results) == frame_count
    maximum = max((item["max_abs_error"] for item in per_joint.values()), default=None)
    passed = None
    if tolerance is not None:
        passed = complete and maximum is not None and maximum <= tolerance
    endpoints = {}
    for label, index in (("first", 0), ("last", len(results) - 1)):
        if results:
            row = results[index]
            endpoints[label] = {
                "time_s": row[0],
                "target": list(row[2:2 + len(columns)]),
                "simulated": list(row[2 + len(columns):]),
                "observed_reference": list(reference[index]) if reference is not None else None,
            }
    return {
        "joint_order": columns,
        "endpoints": endpoints,
        "mode": mode,
        "comparison_reference": "recorded_observation" if reference is not None else "command",
        "frames_expected": frame_count,
        "frames_compared": len(results),
        "complete": complete,
        "max_abs_error": maximum,
        "max_error_tolerance": tolerance,
        "passed": passed,
        "joints": per_joint,
    }


def write_review(path, args, report=None, results=(), failure=None, stage=None):
    lines = [
        "# Joint replay reproducibility review",
        "",
        f"- Trace: {args.trace.name}",
        f"- Segment: {args.segment or 'single/default segment'}",
        f"- Scene: {args.model}",
        f"- Observed reference: {args.reference or 'unavailable'}",
        f"- Replay command: `{shlex.join(sys.argv)}`",
        "",
        "## 1. Can the trace reproduce in simulation?",
        "",
    ]
    if failure is not None:
        lines.append(f"Replay did not complete. Failed during {stage}: {failure}")
    else:
        lines.append(f"Physics replay applied {report['frames_compared']}/{report['frames_expected']} frames.")
        if results:
            lines.append(f"Source time coverage: {results[0][0]:.9g}–{results[-1][0]:.9g} s.")
        if not report["complete"]:
            lines.append("Reproduction is inconclusive because the replay ended before the final sample.")
        elif not args.reference:
            lines.append("Observed-motion reproduction is unverified. Only command tracking can be evaluated.")
        elif report["passed"] is None:
            lines.append("The observations were compared. No acceptance tolerance was supplied.")
        elif report["passed"]:
            lines.append(f"The joint comparison met the supplied tolerance of {args.max_error:g} in joint units.")
        else:
            lines.append(f"The joint comparison exceeded the supplied tolerance of {args.max_error:g} in joint units.")
        if "gravity_m_s2" in report:
            lines.append(f"Effective gravity: {report['gravity_m_s2']} m/s².")
        for name, label in (("pre_replay", "Approach"), ("post_replay", "Return")):
            phase = report.get("transitions", {}).get(name)
            if phase is not None:
                result = "settled" if phase["settled"] else "settling timed out"
                lines.append(f"{label}: {result} after {phase['duration_s']:.3f} s of physics, "
                             f"with peak residual {phase['max_abs_position_error']:.6g}.")
    lines += ["", "## 2. What is the gap?", ""]
    if failure is not None:
        lines.append("No complete joint-gap comparison was established. See the blocker above.")
    else:
        endpoints = report.get("endpoints", {})
        if endpoints:
            lines.append("Joint order: " + ", ".join(report["joint_order"]) + ".")
            for label, values in endpoints.items():
                stamp = values["time_s"]
                simulated = ", ".join(f"{v:.6g}" for v in values["simulated"])
                lines.append(f"- {label.capitalize()} replay observation at {stamp:.9g} s: [{simulated}].")
                if values["observed_reference"] is not None:
                    observed = ", ".join(f"{v:.6g}" for v in values["observed_reference"])
                    lines.append(f"  Original observation: [{observed}].")
            lines.append("")
        basis = "original observed joint positions" if args.reference else "recorded commands"
        lines += [
            f"Signed error is simulated position minus {basis}. Units follow each joint (radians or metres).",
            "",
            "| Joint | RMSE | Peak absolute error | Signed error at peak | Source time (s) |",
            "| --- | ---: | ---: | ---: | ---: |",
        ]
        for joint, gap in report["joints"].items():
            label = joint.replace("|", r"\|")
            lines.append(
                f"| {label} | {gap['rmse']:.6g} | {gap['max_abs_error']:.6g} | "
                f"{gap['signed_error_at_peak']:.6g} | {gap['peak_error_time_s']:.9g} |"
            )
        if "command_tracking" in report and report["command_tracking"]["max_abs_error"] is not None:
            lines += ["", f"Separate command-tracking peak error: {report['command_tracking']['max_abs_error']:.6g}."]
        if args.output:
            lines += ["", f"Replay samples: {args.output.name}."]
        if getattr(args, "body_output", None):
            lines += ["", f"Full-model joint state: {args.body_output.name}."]
        if args.report:
            lines += ["", f"Machine-readable metrics: {args.report.name}."]
    lines += ["", "## 3. What should future logging improve?", ""]
    if failure is not None:
        if stage == "reference alignment":
            learning = "Preserve the original command and observed clocks, their alignment, and sample coverage."
        elif stage == "model loading":
            learning = "Preserve a loadable scene with its assets and a runnable simulator environment."
        elif stage == "trace loading":
            learning = "Verify trace headers, units, timestamps, segment identity, and capture completion at closeout."
        else:
            learning = "Preserve the failing replay log and the effective initial state and actuator setup at the failure boundary."
        lines.append(f"- {learning}")
    if not args.reference:
        lines.append("- Capture the original observed joint positions alongside the time-stamped commands.")
    if args.max_error is None:
        lines.append("- Record the joint-level acceptance tolerance before the next comparable run.")
    if report is not None and report["passed"] is False and report["complete"] and args.reference:
        lines.append("- At the largest gap, check initial state, actuator settings, and command/observation timing against the recorded run.")
    lines += [f"- {note}" for note in args.learning]
    if lines[-1] == "":
        lines.append("- No capture gap identified by this comparison. Record any setup differences found during review.")
    with path.open("x") as destination:
        destination.write("\n".join(lines) + "\n")


def full_state_capture(stream, model, data, columns, *, source_start=0.0, mode="physics"):
    if stream is None:
        return None
    joints = []
    for index in range(model.njnt):
        joints.append({
            "name": model.joint(index).name or None,
            "type": int(model.jnt_type[index]),
            "qpos_start": int(model.jnt_qposadr[index]),
            "qvel_start": int(model.jnt_dofadr[index]),
        })
    stream.write(json.dumps({
        "event": "header", "backend": "mujoco", "command_joint_order": columns,
        "joints": joints, "nq": model.nq, "nv": model.nv,
        "observation_order": "before_corresponding_command" if mode == "physics" else "after_pose_placement",
        "layout": "MuJoCo native qpos and qvel",
    }) + "\n")
    host_start = time.monotonic()

    def capture(phase, source_time=None, target=None, applied=None):
        stream.write(json.dumps({
            "event": "sample", "phase": phase, "source_time_s": source_time,
            "trace_time_s": source_time - source_start if source_time is not None else None,
            "sim_time_s": float(data.time), "host_elapsed_s": time.monotonic() - host_start,
            "requested_target": target, "applied_target": applied,
            "qpos": data.qpos.tolist(), "qvel": data.qvel.tolist(),
        }, allow_nan=False) + "\n")

    return capture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True, help="MuJoCo XML with its referenced assets available")
    parser.add_argument("--trace", type=Path, required=True, help="Named-joint CSV or labbook trajectory-plan JSON")
    parser.add_argument("--segment", help="Segment to replay for a multi-segment trace")
    parser.add_argument("--reference", type=Path, help="Aligned CSV of original observed joint positions")
    parser.add_argument("--reference-segment", help="Segment in the reference CSV if different from --segment")
    parser.add_argument("--joint-map", type=Path, help="JSON object mapping trace columns to MuJoCo joint names")
    parser.add_argument("--viewer", action="store_true", help="Show poses at recorded timing (use mjpython on macOS)")
    parser.add_argument("--speed", type=float, default=1, help="Viewer speed multiplier (default: 1)")
    parser.add_argument("--mode", choices=("physics", "pose"), default="physics")
    parser.add_argument("--motor-gains", type=float, nargs=2, metavar=("KP", "KV"),
                        help="Use a MuJoCo position servo on bounded unit-gear motors")
    parser.add_argument("--trace-dir", type=Path, help="New directory for the three durable traces")
    parser.add_argument("--body-output", type=Path, help="Write full-model qpos and qvel as JSONL")
    parser.add_argument("--output", type=Path, help="Write a new commanded/measured CSV")
    gravity = parser.add_mutually_exclusive_group()
    gravity.add_argument("--gravity", type=float, nargs=3, metavar=("X", "Y", "Z"),
                         help="Physics gravity in m/s² (default: 0 0 -9.81)")
    gravity.add_argument("--model-gravity", action="store_true", help="Use gravity settings from the MJCF")
    parser.add_argument("--report", type=Path, help="Write a new JSON comparison report")
    parser.add_argument("--max-error", type=float, help="Fail above this absolute joint error (rad or m)")
    parser.add_argument("--review", action="store_true", help="Write a reproducibility report beside the input trace")
    parser.add_argument("--learning", action="append", default=[], help="Add a reviewer observation to the review")
    parser.add_argument("--no-transitions", action="store_true", help="Initialize at the trace start for historical replay")
    home_options = parser.add_mutually_exclusive_group()
    home_options.add_argument("--home-position", type=Path, help="Shared labbook home for the traced hinges at start and return")
    home_options.add_argument("--embodiment-profile", type=Path, help="Robot-scoped replay and home profile")
    parser.add_argument("--profile-urdf", type=Path, help="Source URDF used to verify the embodiment profile")
    parser.add_argument("--initial-keyframe", help="Named MuJoCo keyframe for the pre-run pose and state")
    parser.add_argument("--transition-speed", type=float, default=0.25, help="Transition target rate in rad/s or m/s")
    parser.add_argument("--transition-tolerance", type=float, default=0.02, help="Transition position tolerance in joint units")
    parser.add_argument("--transition-velocity-tolerance", type=float, default=0.02,
                        help="Transition velocity tolerance in joint units per second")
    parser.add_argument("--settle-timeout", type=float, default=5.0, help="Physics seconds to settle after each ramp")
    parser.add_argument("--stretch", type=float, default=1.0, help="Scale replay duration independently of viewer speed")
    parser.add_argument("--control-period", type=float,
                        help="Interpolate targets at this nominal publisher period (seconds); physics mode only")
    args = parser.parse_args()
    if not math.isfinite(args.stretch) or args.stretch < 1:
        parser.error("--stretch must be finite and at least 1.")
    if args.control_period is not None and (
        args.mode != "physics" or not math.isfinite(args.control_period) or args.control_period <= 0
    ):
        parser.error("--control-period must be finite and positive and requires physics mode.")
    transition_limits = (
        args.transition_speed, args.transition_tolerance, args.transition_velocity_tolerance, args.settle_timeout
    )
    if not all(math.isfinite(value) and value > 0 for value in transition_limits):
        parser.error("Transition speed, tolerances, and settling timeout must be finite and positive.")
    if bool(args.embodiment_profile) != bool(args.profile_urdf):
        parser.error("--embodiment-profile and --profile-urdf must be supplied together.")
    if (args.home_position or args.embodiment_profile) and (args.initial_keyframe or args.no_transitions or args.mode != "physics"):
        parser.error("--home-position requires physics transitions and supplies their starting pose.")
    if args.initial_keyframe and (args.mode != "physics" or args.no_transitions):
        parser.error("--initial-keyframe requires physics replay with transitions.")
    if args.review and args.mode != "physics":
        parser.error("--review requires physics mode.")
    if args.learning and not args.review:
        parser.error("--learning requires --review.")
    review_path = None
    if args.review:
        label = re.sub(r"[^A-Za-z0-9_.-]+", "-", args.segment or "").strip("-.")
        base = args.trace.stem + (f"-{label}" if label else "")
        base += "-reproducibility"
        attempt = 1
        while True:
            suffix = base if attempt == 1 else f"{base}-{attempt}"
            review_path = args.trace.with_name(suffix + ".md")
            output = args.output or review_path.with_suffix(".csv")
            report_path = args.report or review_path.with_suffix(".json")
            body_path = args.body_output or review_path.with_suffix(".body.jsonl")
            explicit = (args.output, args.report, args.body_output)
            if not any(path.exists() or path.is_symlink() for path in (review_path, output, report_path, body_path)
                       if path not in explicit):
                args.output, args.report, args.body_output = output, report_path, body_path
                break
            attempt += 1
    if (args.gravity is not None and not all(map(math.isfinite, args.gravity))) or (
        args.mode != "physics" and (args.gravity is not None or args.model_gravity)
    ):
        parser.error("Gravity options require physics mode and a finite acceleration vector.")
    if args.max_error is not None and (
        args.mode != "physics" or not math.isfinite(args.max_error) or args.max_error < 0
    ):
        parser.error("--max-error requires physics mode and a finite nonnegative tolerance.")
    if args.reference_segment is not None and args.reference is None:
        parser.error("--reference-segment requires --reference.")
    if args.reference and (args.reference.suffix.lower() != ".csv" or args.mode != "physics"):
        parser.error("--reference requires an observed-position CSV and physics mode.")
    paths = [path.resolve() for path in (args.output, args.report, args.body_output, review_path) if path is not None]
    if len(set(paths)) != len(paths) or any(path.exists() for path in paths):
        parser.error("Output and report must be distinct new files.")
    if args.motor_gains:
        kp, kv = args.motor_gains
        if args.mode != "physics" or not all(map(math.isfinite, (kp, kv))) or kp <= 0 or kv < 0:
            parser.error("--motor-gains requires physics mode with finite KP > 0 and KV >= 0.")
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be finite and positive.")
    stage = "trace loading"
    try:
        columns, frames = load_trace(args.trace, args.segment)
        profile = None
        if args.embodiment_profile:
            profile, profile_sha, args.home_position = load_profile(args.embodiment_profile, args.profile_urdf)
            verify_trajectory_gates(ReplayTrajectory(frames, stretch=args.stretch), profile["gates"])
        reference = None
        if args.reference:
            stage = "reference alignment"
            if args.reference_segment is not None:
                reference_segment = args.reference_segment
            else:
                with args.reference.open(newline="") as stream:
                    reference_segment = args.segment if "segment" in (csv.DictReader(stream).fieldnames or ()) else None
            reference = load_reference(args.reference, reference_segment, columns, frames)
        stage = "model loading"
        mapping = json.loads(args.joint_map.read_text()) if args.joint_map else {}
        import mujoco

        model = mujoco.MjModel.from_xml_path(str(args.model))
        if args.mode == "physics" and not args.model_gravity:
            model.opt.gravity[:] = args.gravity if args.gravity is not None else (0, 0, -9.81)
            model.opt.disableflags &= ~int(mujoco.mjtDisableBit.mjDSBL_GRAVITY)
        data = mujoco.MjData(model)
        if args.initial_keyframe:
            keyframe = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, args.initial_keyframe)
            if keyframe < 0:
                raise ValueError(f"Unknown initial keyframe: {args.initial_keyframe}")
            mujoco.mj_resetDataKeyframe(model, data, keyframe)
        joints = resolve_joints(mujoco, model, columns, mapping)
        addresses = [int(model.jnt_qposadr[joint]) for joint in joints]
        if args.home_position:
            from home_position import load_home_position

            home, home_sha = load_home_position(args.home_position)
            home_joints = list(joints)
            if profile:
                home_joints.extend(
                    joint for joint in range(model.njnt)
                    if joint not in joints and model.joint(joint).name in home["joint_positions_rad"]
                )
            for joint in home_joints:
                address = int(model.jnt_qposadr[joint])
                name = model.joint(joint).name
                if model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE or name not in home["joint_positions_rad"]:
                    raise ValueError(f"No angular home position for model joint {name}.")
                q = home["joint_positions_rad"][name]
                low, high = model.jnt_range[joint]
                if model.jnt_limited[joint] and not low <= q <= high:
                    raise ValueError(f"Home position exceeds model limits for {name}.")
                data.qpos[address] = q
        controls = position_actuators(mujoco, model, joints, args.motor_gains) if args.mode == "physics" else None
        if controls is not None:
            for column, (actuator, gear) in enumerate(controls):
                if model.actuator_ctrllimited[actuator]:
                    low, high = model.actuator_ctrlrange[actuator]
                    candidates = [values[column] for _, values in frames]
                    if not args.no_transitions:
                        candidates.append(float(data.qpos[addresses[column]]))
                    if any(not low <= gear * value <= high for value in candidates):
                        raise ValueError(f"Target or starting pose exceeds actuator control range for {columns[column]}.")
        if controls is None or args.no_transitions:
            data.qpos[addresses] = frames[0][1]
        mujoco.mj_forward(model, data)
        stage = "physics replay"
        stream = args.body_output.open("x", buffering=1) if args.body_output else nullcontext()
        trace_dir = args.trace_dir or (
            args.output.with_suffix(".traces") if args.output else
            Path.cwd() / f"{args.trace.stem}-{uuid4().hex[:8]}.traces"
        )
        layout = [
            {"name": model.joint(i).name, "type": int(model.jnt_type[i]),
             "qpos_start": int(model.jnt_qposadr[i]), "qvel_start": int(model.jnt_dofadr[i])}
            for i in range(model.njnt)
        ]
        metadata = {
            "backend": "mujoco", "mode": args.mode, "stretch": args.stretch,
            "source_path": str(args.trace), "model_path": str(args.model),
            "source_joint_order": columns, "command_joint_order": columns,
            "observed_joint_layout": layout, "state_layout": "MuJoCo native qpos and qvel",
            "observation_order": "before_corresponding_command" if controls else "after_pose_placement",
        }
        print(f"Motion traces: {trace_dir}", file=sys.stderr)
        with stream as body_log, open_trace_bundle(trace_dir, clock_id="simulation", metadata=metadata) as bundle:
            save_mujoco_scene(mujoco, model, data, trace_dir, 1)
            bundle.replay_source(frames, clock_id="original_trace")
            compatibility_capture = full_state_capture(
                body_log, model, data, columns, source_start=frames[0][0], mode=args.mode
            )
            start_sim = float(data.time)
            start_host = time.monotonic()

            def capture(phase, source_time=None, target=None, applied=None):
                bundle.observe_mujoco(data, start_sim, phase=phase, source_time_s=source_time,
                                      host_elapsed_s=time.monotonic() - start_host)
                if compatibility_capture:
                    compatibility_capture(phase, source_time, target, applied)

            def command(phase, values, source_sequence):
                bundle.write("command_trace", float(data.time) - start_sim, phase=phase,
                             source_sequence=source_sequence, mode="position_target", joint_targets=values,
                             actuator_ctrl=data.ctrl.tolist())

            if args.viewer:
                from mujoco import viewer

                viewer_context = viewer.launch_passive(model, data)
            else:
                viewer_context = nullcontext()
            with viewer_context as view:
                results, phases = run_phases(
                    mujoco, model, data, joints, addresses, frames, controls, args, view, capture, command
                )
        stage = "result export"
        if args.output:
            with args.output.open("x", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(("time_s", "elapsed_s", *(f"target:{name}" for name in columns),
                                 *(f"simulated:{name}" for name in columns),
                                 *(f"reference:{name}" for name in columns if reference is not None)))
                if reference is None:
                    writer.writerows(results)
                else:
                    writer.writerows((*row, *values) for row, values in zip(results, reference))
        report = summarize(columns, results, len(frames), args.max_error, args.mode, reference)
        if phases:
            report["transitions"] = phases
        report["replay_schedule"] = "source_time" if args.mode == "physics" else "direct_pose"
        report["target_interpolation"] = "linear" if args.control_period is not None else "sample_hold"
        report["control_period_s"] = args.control_period
        report["stretch"] = args.stretch
        if profile:
            report["embodiment_profile"] = {"sha256": profile_sha, "gates": profile["gates"]}
        report["trace_bundle"] = str(trace_dir)
        report["full_state_log"] = str(args.body_output) if args.body_output else None
        report["inputs"] = {
            "model": str(args.model),
            "trace": str(args.trace),
            "segment": args.segment,
            "reference": str(args.reference) if args.reference else None,
            "reference_segment": reference_segment if reference is not None else None,
        }
        if args.home_position:
            report["inputs"]["home_position"] = {"id": home["id"], "sha256": home_sha}
        if reference is not None:
            report["command_tracking"] = summarize(columns, results, len(frames), None, args.mode)
        if args.mode == "physics":
            gravity_disabled = model.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_GRAVITY)
            report["gravity_m_s2"] = [0.0, 0.0, 0.0] if gravity_disabled else model.opt.gravity.tolist()
        if args.report:
            with args.report.open("x") as output:
                json.dump(report, output, indent=2, allow_nan=False)
                output.write("\n")
    except (ImportError, OSError, ValueError, KeyError, TypeError, AttributeError, RuntimeError) as error:
        if review_path:
            try:
                write_review(review_path, args, failure=error, stage=stage)
                print(f"Review: {review_path}", file=sys.stderr)
            except OSError as review_error:
                print(f"Could not write review: {review_error}", file=sys.stderr)
        parser.exit(1, f"Replay failed: {error}\n")
    if review_path:
        try:
            write_review(review_path, args, report=report, results=results)
        except OSError as error:
            parser.exit(1, f"Could not write review: {error}\n")
        print(f"Review: {review_path}")
    print(f"Applied {len(results)}/{len(frames)} frames to {len(addresses)} joints ({args.mode}).")
    if report["max_abs_error"] is not None:
        print(f'Peak absolute joint error against {report["comparison_reference"]}: {report["max_abs_error"]:.6g} (joint units).')
    if report["passed"] is not None:
        print("Match passed." if report["passed"] else "Match failed.")
    unsettled = [name for name in ("pre_replay", "post_replay") if name in phases and not phases[name]["settled"]]
    if unsettled:
        print("Settling timed out: " + ", ".join(unsettled), file=sys.stderr)
    return int(bool(unsettled) or not report["complete"] or report["passed"] is False)


if __name__ == "__main__":
    sys.exit(main())
