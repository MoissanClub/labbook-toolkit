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



def load_trace(path, segment):
    if path.suffix.lower() == ".json":
        plan = json.loads(path.read_text())
        segments = plan["segments"]
        if segment is None and len(segments) == 1:
            segment = next(iter(segments))
        if segment not in segments:
            raise ValueError("Select a segment: " + ", ".join(segments))
        frames = segments[segment]
        columns = list(frames[0]["action"]) if frames else []
        rows = [(frame["time_s"], frame["action"]) for frame in frames]
    else:
        with path.open(newline="") as stream:
            reader = csv.DictReader(stream)
            names = reader.fieldnames or []
            if "time_s" not in names or len(set(names)) != len(names):
                raise ValueError("CSV requires unique columns and a time_s column.")
            columns = [name for name in names if name not in {"segment", "sequence", "time_s"}]
            records = list(reader)
        if any(None in row for row in records):
            raise ValueError("CSV rows contain extra fields.")
        if "segment" in names:
            segments = sorted({row["segment"] or "" for row in records})
            if segment is None and len(segments) == 1:
                segment = segments[0]
            if segment not in segments:
                raise ValueError("Select a segment: " + ", ".join(segments))
            records = [row for row in records if row["segment"] == segment]
        elif segment is not None:
            raise ValueError("--segment requires a segment column or a JSON trajectory plan.")
        rows = [(row["time_s"], {name: row[name] for name in columns}) for row in records]

    if not rows or not columns or any(not name.strip() for name in columns):
        raise ValueError("The trace needs at least one frame and one named joint.")
    frames = []
    for index, (timestamp, positions) in enumerate(rows, start=1):
        if set(positions) != set(columns):
            raise ValueError(f"Frame {index} has a different set of joints.")
        values = tuple(float(positions[name]) for name in columns)
        stamp = float(timestamp)
        if not all(math.isfinite(value) for value in (stamp, *values)):
            raise ValueError(f"Frame {index} contains a non-finite timestamp or position.")
        if frames and stamp <= frames[-1][0]:
            raise ValueError(f"Timestamps must increase strictly (frame {index}).")
        frames.append((stamp, values))
    if not math.isfinite(frames[-1][0] - frames[0][0]):
        raise ValueError("Trace duration must be finite.")
    return columns, frames


def model_name(column):
    name = column.removesuffix(".q")
    if re.fullmatch(r"k(?:(?:Left|Right)(?:Shoulder(?:Pitch|Roll|Yaw)|Elbow|Wrist(?:Roll|Pitch|Yaw)|Hip(?:Pitch|Roll|Yaw)|Knee|Ankle(?:Pitch|Roll))|Waist(?:Pitch|Roll|Yaw))", name):
        return re.sub(r"(?<!^)(?=[A-Z])", "_", name[1:]).lower() + "_joint"
    return name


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


def apply_targets(data, controls, positions):
    for (actuator, gear), position in zip(controls, positions):
        data.ctrl[actuator] = gear * position


def transition(mujoco, model, data, joints, controls, target, args, view):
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
        ramp_done = elapsed >= duration - 1e-12
        position_error = max(abs(actual - desired) for actual, desired in zip(data.qpos[qadr], target))
        velocity = max(abs(value) for value in data.qvel[vadr])
        settled = ramp_done and position_error <= args.transition_tolerance and velocity <= args.transition_velocity_tolerance
        if settled or elapsed >= duration + args.settle_timeout - 1e-12:
            apply_targets(data, controls, target)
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
            apply_targets(data, controls, (start + weight * (end - start) for start, end in zip(origin, target)))
            physics_step(mujoco, model, data, started + elapsed + step)
        if active_view and elapsed >= next_display:
            view.sync()
            next_display = elapsed + 1 / 60
            delay = wall_start + (elapsed + step) / args.speed - time.monotonic()
            while delay > 0 and view.is_running():
                time.sleep(min(delay, 0.05))
                delay = wall_start + (elapsed + step) / args.speed - time.monotonic()


def replay(mujoco, model, data, addresses, frames, controls, view=None, speed=1.0):
    started = time.monotonic()
    first = frames[0][0]
    simulation_start = float(data.time)
    results = []
    for index, (timestamp, positions) in enumerate(frames):
        elapsed = timestamp - first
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
                if index:
                    physics_step(mujoco, model, data, simulation_start + elapsed)
                apply_targets(data, controls, positions)
            measured = tuple(float(value) for value in data.qpos[addresses])
            if not all(math.isfinite(value) for value in measured):
                raise RuntimeError("MuJoCo produced non-finite joint positions.")
            results.append((timestamp, elapsed, *positions, *measured))
        if view is not None:
            view.sync()
    return results


def run_phases(mujoco, model, data, joints, addresses, frames, controls, args, view):
    phases = {}
    if controls is None or args.no_transitions:
        return replay(mujoco, model, data, addresses, frames, controls, view, args.speed), phases

    original = tuple(data.qpos[addresses])
    phases["speed_limit"] = args.transition_speed
    phases["position_tolerance"] = args.transition_tolerance
    phases["velocity_tolerance"] = args.transition_velocity_tolerance
    phases["pre_replay"] = transition(mujoco, model, data, joints, controls, frames[0][1], args, view)
    results = []
    if phases["pre_replay"]["settled"]:
        results = replay(mujoco, model, data, addresses, frames, controls, view, args.speed)
    phases["post_replay"] = transition(mujoco, model, data, joints, controls, original, args, view)
    return results, phases


def load_reference(path, segment, columns, frames):
    reference_columns, reference = load_trace(path, segment)
    if set(reference_columns) != set(columns):
        raise ValueError("The reference and command traces must name the same joints.")
    if len(reference) != len(frames):
        raise ValueError("Reference frame count differs from the commands. Align and record both streams first.")
    order = [reference_columns.index(name) for name in columns]
    aligned = []
    for index, ((timestamp, _), (reference_time, values)) in enumerate(zip(frames, reference), start=1):
        if not math.isclose(timestamp, reference_time, rel_tol=0, abs_tol=1e-9):
            raise ValueError(f"Reference timestamp differs at frame {index}. Align and record both streams first.")
        aligned.append(tuple(values[column] for column in order))
    return aligned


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
    parser.add_argument("--home-position", type=Path, help="Shared labbook home for the traced hinges at start and return")
    parser.add_argument("--initial-keyframe", help="Named MuJoCo keyframe for the pre-run pose and state")
    parser.add_argument("--transition-speed", type=float, default=0.25, help="Transition target rate in rad/s or m/s")
    parser.add_argument("--transition-tolerance", type=float, default=0.02, help="Transition position tolerance in joint units")
    parser.add_argument("--transition-velocity-tolerance", type=float, default=0.02,
                        help="Transition velocity tolerance in joint units per second")
    parser.add_argument("--settle-timeout", type=float, default=5.0, help="Physics seconds to settle after each ramp")
    args = parser.parse_args()
    transition_limits = (
        args.transition_speed, args.transition_tolerance, args.transition_velocity_tolerance, args.settle_timeout
    )
    if not all(math.isfinite(value) and value > 0 for value in transition_limits):
        parser.error("Transition speed, tolerances, and settling timeout must be finite and positive.")
    if args.home_position and (args.initial_keyframe or args.no_transitions or args.mode != "physics"):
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
            if not any(path.exists() or path.is_symlink() for path in (review_path, output, report_path) if path not in (args.output, args.report)):
                args.output, args.report = output, report_path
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
    paths = [path.resolve() for path in (args.output, args.report, review_path) if path is not None]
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
            for joint, address in zip(joints, addresses, strict=True):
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
        if args.viewer:
            from mujoco import viewer

            with viewer.launch_passive(model, data) as view:
                results, phases = run_phases(mujoco, model, data, joints, addresses, frames, controls, args, view)
        else:
            results, phases = run_phases(mujoco, model, data, joints, addresses, frames, controls, args, None)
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
