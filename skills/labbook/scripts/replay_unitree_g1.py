#!/usr/bin/env python3
"""Prepare an observed simulation arm path for the reviewed G1-29 executor."""

import argparse
from contextlib import nullcontext
import hashlib
import json
import math
from pathlib import Path
import subprocess
import runpy
import sys
import xml.etree.ElementTree as ET

from g1_measurement_gate import PairedMeasurement
from g1_replay_capture import capture_replay, save_scene
from embodiment_profile import load_profile, verify_trajectory_gates
from g1_replay_review import review_setup, save_review
from home_position import load_home_position
from replay_core import ReplayTrajectory, load_combined_trace, model_name
from g1_replay_session import (
    HANDOFF, HOME_TIMEOUT, HOME_TOLERANCE, REGULAR_STANDING, EmergencyStop, EnglishAnnouncements,
    HandoffTransport, PelvisTiltDiagnostics, keyboard, run, speech_program, validate_motion_limits, validate_path, wait_regular,
)

ARM_KEYS = tuple(
    f"k{side}{joint}.q"
    for side in ("Left", "Right")
    for joint in ("ShoulderPitch", "ShoulderRoll", "ShoulderYaw", "Elbow", "WristRoll", "WristPitch", "WristYaw")
)
SDK_REVISION = "87e29c262105ed724c41a98b9c619346d3f985e5"
TIMED_SDK_REVISION = "1ae0d349bb0632458c12dfb5a4ecb65810f24ad5"
SDK_FILES = (
    "src/lerobot/robots/unitree_g1/g1_arm_sdk.py",
    "examples/unitree_g1/validate_arm_sdk.py",
)
PLAN_VERSION = 2
POSITION_STREAM = "published_observed"
SOURCE_CLOCK = "source_time_s"
OBSERVATION_ORDER = "before_corresponding_command"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def checked_values(mapping):
    if not isinstance(mapping, dict) or set(mapping) != set(ARM_KEYS):
        raise ValueError("Each sample must contain exactly the 14 named G1-29 arm joints.")
    values = [mapping[key] for key in ARM_KEYS]
    if any(isinstance(value, bool) for value in values):
        raise ValueError("Joint positions must be numeric.")
    values = [float(value) for value in values]
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Joint positions must be finite.")
    return values


def trace_data(path):
    if path.suffix.lower() != ".csv":
        raise ValueError("Prepare expects a combined simulation trace CSV.")
    frames = load_combined_trace(path, POSITION_STREAM, ARM_KEYS)
    return frames, frames[0][1]


def joint_limits(urdf):
    joints = {joint.get("name"): joint for joint in ET.parse(urdf).getroot().findall("joint")}
    limits = []
    for key in ARM_KEYS:
        joint = joints.get(model_name(key))
        if joint is None or joint.get("type") != "revolute":
            raise ValueError(f"Reviewed URDF is missing a revolute joint for {key}.")
        item = joint.find("limit")
        if item is None:
            raise ValueError(f"Reviewed URDF is missing joint limits for {key}.")
        limits.append((float(item.attrib["lower"]), float(item.attrib["upper"])))
    if any(not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi for lo, hi in limits):
        raise ValueError("URDF joint limits must be finite and ordered.")
    return limits


def project_to_joint_limits(frames, limits):
    clipped_values = 0
    clipped_samples = 0
    clipped_joints = set()
    maximum_correction = 0.0
    projected = []
    for timestamp, values in frames:
        result = []
        sample_clipped = False
        for key, value, (low, high) in zip(ARM_KEYS, values, limits):
            bounded = min(max(value, low), high)
            correction = abs(bounded - value)
            if correction:
                clipped_values += 1
                sample_clipped = True
                clipped_joints.add(key)
                maximum_correction = max(maximum_correction, correction)
            result.append(bounded)
        clipped_samples += sample_clipped
        projected.append((timestamp, result))
    return projected, {
        "applied": bool(clipped_values),
        "clipped_value_count": clipped_values,
        "clipped_sample_count": clipped_samples,
        "maximum_abs_correction_rad": maximum_correction,
        "joints": sorted(clipped_joints),
    }


def check_plan(plan, label, urdf):
    if (
        plan["version"] != PLAN_VERSION or plan["kind"] != "trajectories"
        or plan["profile"]["embodiment"] != "g1_29"
        or plan["profile"]["urdf_sha256"] != digest(urdf.read_bytes())
    ):
        raise ValueError("Replay plan version, embodiment, or URDF digest does not match.")
    provenance = plan.get("provenance", {})
    if (
        provenance.get("position_stream") != POSITION_STREAM
        or provenance.get("source_clock") != SOURCE_CLOCK
        or provenance.get("observation_order") != OBSERVATION_ORDER
        or not isinstance(provenance.get("joint_limit_projection"), dict)
    ):
        raise ValueError("Replay plan must use published_observed positions on the source_time_s clock.")
    rows = plan["segments"][label]
    if len(rows) < 2:
        raise ValueError("A trajectory needs at least two samples.")
    times = [float(row["time_s"]) for row in rows]
    if times[0] != 0 or not all(math.isfinite(t) for t in times) or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Plan timestamps must start at zero and increase strictly.")
    limits = joint_limits(urdf)
    expected = rows[0]["measured"]
    if not isinstance(expected, list) or len(expected) != len(ARM_KEYS):
        raise ValueError("Plan must include all 14 original measured starting positions.")
    initial = checked_values(dict(zip(ARM_KEYS, expected)))
    positions = [checked_values(row["action"]) for row in rows]
    for frame in [initial, *positions]:
        for key, value, (low, high) in zip(ARM_KEYS, frame, limits):
            if value < low or value > high:
                raise ValueError(f"{key}: {value:g} rad is outside the URDF joint range [{low:g}, {high:g}].")
    return times, initial, positions


def prepare(args):
    frames, initial = trace_data(args.trace)
    frames, projection = project_to_joint_limits(frames, joint_limits(args.urdf))
    first_time = frames[0][0]
    rows = [
        {"time_s": timestamp - first_time, "action": dict(zip(ARM_KEYS, values))}
        for timestamp, values in frames
    ]
    rows[0]["measured"] = initial
    plan = {
        "version": PLAN_VERSION,
        "kind": "trajectories",
        "profile": {"embodiment": "g1_29", "urdf_sha256": digest(args.urdf.read_bytes())},
        "segments": {args.label: rows},
        "provenance": {
            "trace_sha256": digest(args.trace.read_bytes()),
            "source_start_time_s": first_time,
            "position_stream": POSITION_STREAM,
            "source_clock": SOURCE_CLOCK,
            "observation_order": OBSERVATION_ORDER,
            "joint_limit_projection": projection,
        },
    }
    check_plan(plan, args.label, args.urdf)
    payload = (json.dumps(plan, indent=2, allow_nan=False) + "\n").encode()
    with args.output.open("xb") as stream:
        stream.write(payload)
    print(f"Prepared {len(rows)} frames over {rows[-1]['time_s']:.6g} s. No robot connection.")
    print(f"Plan: {args.output}\nSHA-256: {digest(payload)}")


def verify_checkout(checkout, revision, files):
    root = checkout.resolve(strict=True)
    head = subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip()
    if head != revision:
        raise ValueError(f"{root} must be checked out at reviewed revision {revision}.")
    status = subprocess.check_output(
        ["git", "-C", str(root), "status", "--porcelain", "--untracked-files=all"], text=True
    )
    if status.strip():
        raise ValueError(f"Reviewed checkout has local changes: {root}")
    for file in files:
        expected = subprocess.check_output(["git", "-C", str(root), "show", f"{revision}:{file}"])
        if (root / file).read_bytes() != expected:
            raise ValueError(f"Checkout file differs from the reviewed commit: {file}")
    return root


def damping_action(contract, path):
    reviewed = contract.get("emergency_damping", {})
    if reviewed.get("reviewed") is not True or reviewed.get("sha256") != digest(path.read_bytes()):
        raise ValueError("The contract must approve the exact robot-host damping command by SHA-256.")
    if not path.is_file():
        raise ValueError("The damping command must be an executable file.")
    if not path.stat().st_mode & 0o111:
        raise ValueError("The reviewed damping command is not executable.")

    def damp():
        try:
            subprocess.run([str(path)], check=True, timeout=3, start_new_session=True)
        except (OSError, subprocess.SubprocessError) as error:
            raise RuntimeError(f"Damping request failed. Use the independent robot stop: {error}") from error
        print("Damping command completed. Verify Damping mode on the robot.", flush=True)
    return damp


G1_MAX_GATES = {
    "max_velocity": "command_speed_rad_s",
    "max_acceleration": "command_acceleration_rad_s2",
    "max_measured_velocity": "observed_speed_rad_s",
    "max_tracking_error": "tracking_error_rad",
    "max_tilt_rad": "pelvis_tilt_rad",
    "max_displacement": "acquisition_displacement_rad",
    "max_state_age_s": "feedback_age_s",
    "command_timeout_s": "command_timeout_s",
    "max_integration_step_s": "integration_step_s",
    "max_feedforward": "gravity_feedforward_nm",
}
G1_MOTION_GATES = {
    "trace_displacement_rad": "trace_displacement_rad",
    "trace_tracking_margin_rad": "trace_tracking_margin_rad",
    "transition_velocity_rad_s": "transition_speed_rad_s",
    "transition_acceleration_rad_s2": "transition_acceleration_rad_s2",
}


def check_embodiment_contract(profile, contract, stage):
    if contract.get("robot_serial") != profile["robot_serial"]:
        raise ValueError("Contract and embodiment profile identify different robots.")
    sdk = contract["arm_sdk"]
    gates = profile["gates"]
    if sdk["period_s"] != gates["command_period_s"]:
        raise ValueError("Contract publisher period differs from embodiment profile.")
    for key, gate in G1_MAX_GATES.items():
        value = sdk.get(key)
        if key == "max_integration_step_s" and value is None:
            value = sdk["period_s"]
        upper = gates[gate]
        if type(upper) not in (float, int) or not math.isfinite(upper) or not 0 < value <= upper:
            raise ValueError(f"Contract {key} exceeds embodiment gate {gate}.")
    for key, gate, within in (
        ("lower", "joint_lower_rad", lambda value, bound: value >= bound),
        ("upper", "joint_upper_rad", lambda value, bound: value <= bound),
        ("torque_limits", "joint_torque_nm", lambda value, bound: value <= bound),
    ):
        if not all(within(value, bound) for value, bound in zip(sdk[key], gates[gate], strict=True)):
            raise ValueError(f"Contract {key} exceeds the embodiment joint envelope.")
    if stage != "hold":
        limits = contract["motion_limits"]
        for key, gate in G1_MOTION_GATES.items():
            value = limits.get(key, limits["trace_displacement_rad"] if key == "trace_tracking_margin_rad" else None)
            if value is None or not 0 < value <= gates[gate]:
                raise ValueError(f"Contract {key} exceeds embodiment gate {gate}.")
    if contract.get("emergency_damping", {}).get("sha256") != profile["emergency_state"]["executable_sha256"]:
        raise ValueError("Contract Damping executable differs from embodiment profile.")


def execute(args):
    raw = args.plan.read_bytes()
    plan = json.loads(raw)
    times, _, positions = check_plan(plan, args.label, args.urdf)
    source = (args.label, times, positions)
    profile = None
    home_path = args.home_position
    if getattr(args, "embodiment_profile", None):
        profile, profile_sha, home_path = load_profile(args.embodiment_profile, args.urdf)
        if profile["embodiment"] != "g1_29" or profile["emergency_state"]["name"] != "Damping":
            raise ValueError("This adapter requires a G1-29 profile with a Damping procedure.")
    revision = SDK_REVISION
    if profile and "sdk_revision" in profile:
        revision = profile["sdk_revision"]
        if revision not in (SDK_REVISION, TIMED_SDK_REVISION):
            raise ValueError("Embodiment profile identifies an unsupported SDK revision.")
    if args.stage in ("static", "replay") and args.mode != "template":
        candidate = json.loads(args.contract.read_bytes()).get("replay_scope", {}).get("sdk_revision")
        if profile is None and candidate == TIMED_SDK_REVISION:
            revision = candidate
    sdk = verify_checkout(args.sdk_checkout, revision, SDK_FILES)
    sys.path.insert(0, str(sdk / "src"))
    import numpy as np
    from lerobot.robots.unitree_g1 import g1_arm_sdk

    if Path(g1_arm_sdk.__file__).resolve() != (sdk / SDK_FILES[0]).resolve():
        raise ValueError("Python did not load the reviewed Arm SDK checkout.")
    if tuple(g1_arm_sdk.ARM_KEYS) != ARM_KEYS:
        raise ValueError("The reviewed Arm SDK joint order does not match this tool.")
    body_joints = sorted(g1_arm_sdk.G1_29_JointIndex, key=lambda joint: joint.value)
    if [joint.value for joint in body_joints] != list(range(29)):
        raise ValueError("Expected G1-29 body feedback in motor slots 0 through 28.")
    validation = runpy.run_path(str(sdk / SDK_FILES[1]))
    handoff = HANDOFF
    reference = None
    if home_path:
        reference, home_sha = load_home_position(home_path)
        body_names = {model_name(f"{joint.name}.q") for joint in g1_arm_sdk.G1_29_JointIndex}
        if (reference["embodiment"] != "g1_29" or reference["urdf_sha256"] != digest(args.urdf.read_bytes())
                or set(reference["joint_positions_rad"]) != body_names):
            raise ValueError("Home position must match the G1-29 model, URDF and all 29 body joints.")
        handoff = dict(HANDOFF, home_position_sha256=home_sha, home_position_id=reference["id"],
                       home_target_rad=[reference["joint_positions_rad"][model_name(k)] for k in ARM_KEYS])
    home = np.asarray(handoff["home_target_rad"])
    scope = {"stage": args.stage, "label": args.label, "stretch": args.stretch, "sdk_revision": revision,
             "normal_handoff": handoff}
    if profile:
        scope["embodiment_profile_sha256"] = profile_sha
    if args.stage != "hold":
        scope["transitions"] = {"start": "live_acquisition", "first_target": "first_trace_sample",
                                "return": "bounded_ramp_to_home_then_settle",
                                "travel": "endpoint_ranges_with_tracking_margin", "trace_origin": "first_trace_sample",
                                "clock": "elapsed_with_feedback"}
    if args.mode == "template":
        draft = validation["contract_template"](args.urdf)
        if reference:
            draft["robot_serial"] = reference["robot_serial"]
        draft["arm_sdk"].update(release_timeout_s=HOME_TIMEOUT, release_tolerance=HOME_TOLERANCE, release_blend_s=2.0)
        if args.stage != "hold":
            arm = draft["arm_sdk"]
            draft["motion_limits"] = {"target_duration_s": 30.0, "trace_displacement_rad": arm["max_displacement"],
                                      "transition_velocity_rad_s": arm["max_velocity"],
                                      "transition_acceleration_rad_s2": arm["max_acceleration"]}
            arm["max_displacement"] = max(hi - lo for hi, lo in zip(arm["upper"], arm["lower"], strict=True))
        draft.update(replay_scope=scope, replay_plan_sha256=digest(raw),
                     emergency_damping={"reviewed": False, "sha256": ""})
        if profile:
            gates = profile["gates"]
            arm = draft["arm_sdk"]
            arm.update({key: gates[gate] for key, gate in G1_MAX_GATES.items()})
            arm.update(period_s=gates["command_period_s"], lower=gates["joint_lower_rad"],
                       upper=gates["joint_upper_rad"], torque_limits=gates["joint_torque_nm"])
            if args.stage != "hold":
                draft["motion_limits"].update({key: gates[gate] for key, gate in G1_MOTION_GATES.items()})
            draft["emergency_damping"]["sha256"] = profile["emergency_state"]["executable_sha256"]
            check_embodiment_contract(profile, draft, args.stage)
        with args.output.open("x") as stream:
            json.dump(draft, stream, indent=2)
        print(f"Wrote unreviewed {args.stage} contract template to {args.output}")
        return
    contract_raw = args.contract.read_bytes()
    contract = json.loads(contract_raw)
    simulated = args.mode == "rehearse"
    reviewing = args.mode == "review"
    if not simulated and not reviewing and contract.get("reviewed") is not True:
        raise ValueError("Hardware contract is still a draft; operator review is pending.")
    if contract.get("replay_plan_sha256") != digest(raw):
        raise ValueError("The reviewed hardware contract must identify this exact plan by SHA-256.")
    if contract.get("urdf_sha256") != digest(args.urdf.read_bytes()):
        raise ValueError("The reviewed contract must identify this exact URDF by SHA-256.")
    if reference and contract.get("robot_serial") != reference["robot_serial"]:
        raise ValueError("Home position and contract identify different robots.")
    if profile:
        check_embodiment_contract(profile, contract, args.stage)
    if contract.get("replay_scope") != scope:
        raise ValueError("Contract must match the stage, segment, stretch, SDK revision and selected handoff home.")
    if args.mode != "check" and (args.output.exists() or args.output.is_symlink() or not args.output.parent.is_dir()):
        raise ValueError("Choose a new output filename inside an existing directory.")
    if reviewing:
        if contract.get("reviewed") is not False:
            raise ValueError("Review expects an unapproved setup draft.")
        if contract["emergency_damping"]["sha256"] != digest(args.damping_command.read_bytes()):
            raise ValueError("Damping executable differs from the setup draft.")
    elif not simulated:
        damp = damping_action(contract, args.damping_command.resolve(strict=True))
    else:
        damp = lambda: print("Simulation Damping event")
    cfg = validation["validate_contract"](contract, args.urdf, not (simulated or reviewing), phase="hold" if args.stage == "hold" else None)
    if (cfg.release_timeout_s, cfg.release_tolerance, cfg.release_blend_s) != (HOME_TIMEOUT, HOME_TOLERANCE, 2.0):
        raise ValueError("Contract release settings differ from the handoff schedule.")
    if simulated and cfg.expected_mode_machine is None:
        cfg.expected_mode_machine = 0
    if args.stage != "replay":
        times, positions = times[:1], positions[:1]
    trajectory = ReplayTrajectory(list(zip(times, positions, strict=True)), stretch=args.stretch)
    if profile and args.stage == "replay":
        verify_trajectory_gates(trajectory, profile["gates"])
    times = np.asarray(trajectory.times)
    points = np.asarray(trajectory.targets)
    if not np.isfinite(times).all() or (args.stage != "hold" and (np.any(points < cfg.lower) or np.any(points > cfg.upper))):
        raise ValueError("Replay exceeds reviewed timing or joint limits.")
    validate_path(cfg, home if args.stage == "hold" else points, home)
    motion_limits = None
    if args.stage != "hold":
        motion_limits = contract["motion_limits"]
        validate_motion_limits(cfg, motion_limits, points)
    if args.stage == "replay":
        dt = np.diff(times)
        velocity = np.diff(points, axis=0) / dt[:, None]
        padded = np.vstack((np.zeros(len(ARM_KEYS)), velocity, np.zeros(len(ARM_KEYS))))
        intervals = np.r_[dt[0], (dt[:-1] + dt[1:]) / 2, dt[-1]]
        if np.max(np.abs(velocity)) > cfg.max_velocity:
            raise ValueError("Replay timing exceeds reviewed velocity.")
        if np.any(np.abs(np.diff(padded, axis=0)) > cfg.max_acceleration * intervals[:, None]):
            raise ValueError("Replay timing exceeds reviewed acceleration.")
    voice = speech_program()
    if not voice:
        raise ValueError("Hardware replay requires an English speech backend (say, espeak-ng, espeak, or spd-say).")
    if reviewing:
        try:
            review_setup(contract, args.damping_command.resolve(strict=True), ARM_KEYS)
        except (KeyboardInterrupt, EOFError):
            raise ValueError("Review cancelled. No approval saved.") from None
        damping_action(contract, args.damping_command.resolve(strict=True))
        validation["validate_contract"](contract, args.urdf, True, phase=args.stage)
        save_review(args.output, contract)
        print(f"Saved {args.stage} setup approved by {contract['reviewer']}.")
        return
    if args.mode == "check":
        print(f"Offline contract and plan checks passed for {args.stage}. Live readiness pending.")
        return
    measurement = None if simulated else PairedMeasurement(cfg, contract)
    announce = EnglishAnnouncements(voice)
    trace_dir = getattr(args, "trace_dir", None) or args.output.with_suffix(".traces")
    slots = {f"{joint.name}.q": int(joint.value) for joint in body_joints}
    print(f"Motion traces: {trace_dir}", flush=True)
    with (keyboard() as poll, args.output.open("x", buffering=1) as log,
          capture_replay(trace_dir, measurement=measurement, urdf=args.urdf, contracts=[contract], keys=ARM_KEYS,
                         body_keys=list(slots), simulated=simulated, weight_slot=g1_arm_sdk.WEIGHT_SLOT,
                         sources=[source], event_log=args.output.name,
                         metadata=dict(plan_sha256=digest(raw), contract_sha256=digest(contract_raw),
                                       stretch=args.stretch)) as capture):
        log.write(json.dumps({
            "measurement_id": measurement.expected["measurement_id"] if measurement else None,
            "event": "header", "plan_sha256": digest(raw), "contract_sha256": digest(contract_raw),
            "label": args.label, "stretch": args.stretch, "joint_order": ARM_KEYS,
            "body_joint_order": [f"{joint.name}.q" for joint in body_joints],
            "urdf_sha256": plan["profile"]["urdf_sha256"],
            "replay_scope": scope,
            "position_stream": plan["provenance"]["position_stream"],
            "source_clock": plan["provenance"]["source_clock"],
            "observation_order": plan["provenance"]["observation_order"],
            "backend": "simulation" if simulated else "hardware",
            "target_interpolation": "linear",
            "damping_command_sha256": None if simulated else contract["emergency_damping"]["sha256"],
        }) + "\n")
        if simulated:
            # Seed before the first feedback sample and before the simulated stock
            # controller records its initial holding target.
            class StandingSimulation(validation["SimulationTransport"]):
                def _run(self, callback):
                    if reference:
                        self.sim.reset(self.sim.scatter_arm(home))
                    save_scene(self.sim, trace_dir)
                    super()._run(callback)

            transport = StandingSimulation(args.urdf)
        else:
            transport = g1_arm_sdk.ArmSDKTransport()
        class ReplayArmSDK(PelvisTiltDiagnostics, g1_arm_sdk.G1ArmSDK):
            """Run the pinned SDK guards and preserve the IMU sample on a tilt fault."""

        transport = HandoffTransport(transport, g1_arm_sdk.WEIGHT_SLOT, compact_feedback=revision == TIMED_SDK_REVISION)
        transport.capture = capture
        robot = ReplayArmSDK(cfg, transport=transport)
        if simulated:
            mode_reader = nullcontext(lambda: REGULAR_STANDING)
        else:
            from g1_replay_mode import sport_mode_reader

            mode_reader = sport_mode_reader(cfg)
        with mode_reader as read_mode:
            run(robot, cfg, ARM_KEYS, times, points, poll, log, damp, announce,
                args.stretch, args.stage, read_mode=read_mode, home=home, motion_limits=motion_limits,
                trajectory=trajectory)


def check_mode(args):
    """Read-only live gate check, using the passive recorder's own FSM subscriber."""
    from g1_telemetry import record

    voice = speech_program()
    announce = EnglishAnnouncements(voice) if voice else print
    def check(read_mode):
        def controls(_phase):
            if poll() in {"complete", "stop"}:
                raise KeyboardInterrupt

        def report(_event, *, observed, required):
            print(f"Locomotion FSM/submode {observed}, required {required}", flush=True)

        try:
            with keyboard() as poll:
                wait_regular(read_mode, controls, report, announce)
        except KeyboardInterrupt:
            raise SystemExit("Read-only mode check cancelled.")
    info = record(args.output, args.network_interface, args.domain_id, seconds=None, mode_check=check)
    if info["outcome"] == "failed_baseline":
        raise RuntimeError("Live mode check lacks valid body or FSM evidence.")
    print("Measurement coverage:", info["outcome"])
    print("PASS: fresh stationary Regular mode (501/0). Read-only check complete.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    probe = modes.add_parser("check-mode", help="Validate live Regular-mode telemetry without acquiring the arms")
    probe.add_argument("--output", type=Path, required=True, help="New private measurement folder")
    probe.add_argument("--network-interface", required=True)
    probe.add_argument("--domain-id", type=int, default=0)
    for name in ("prepare", "template", "review", "check", "rehearse", "execute"):
        mode = modes.add_parser(name)
        mode.add_argument("--label", required=True, help="Exact segment label")
        mode.add_argument("--urdf", type=Path, required=True)
        if name != "check":
            mode.add_argument("--output", type=Path, required=True, help="A new output file")
        if name != "prepare":
            home = mode.add_mutually_exclusive_group()
            home.add_argument("--home-position", type=Path, help="Shared labbook home-position JSON")
            home.add_argument("--embodiment-profile", type=Path, help="Robot-scoped replay and home profile")
            mode.add_argument("--plan", type=Path, required=True)
            mode.add_argument("--sdk-checkout", type=Path, required=True)
            mode.add_argument("--stage", choices=("hold", "static", "replay"), required=True)
            mode.add_argument("--stretch", type=float, default=5.0, help="Duration multiplier (default 5; fastest 1)")
        if name in ("rehearse", "execute"):
            mode.add_argument("--trace-dir", type=Path, help="New directory for the three durable traces")
        if name in ("review", "check", "rehearse", "execute"):
            mode.add_argument("--contract", type=Path, required=True)
        if name in ("review", "check", "execute"):
            mode.add_argument("--damping-command", type=Path, required=True)
    modes.choices["prepare"].add_argument("--trace", type=Path, required=True)
    command = modes.choices["execute"]
    command.add_argument("--enable-motion", action="store_true", required=True)
    args = parser.parse_args()
    if args.mode not in ("prepare", "check-mode") and (not math.isfinite(args.stretch) or args.stretch < 1):
        parser.error("--stretch must be finite and at least 1.")
    try:
        if args.mode == "check-mode":
            check_mode(args)
        else:
            (prepare if args.mode == "prepare" else execute)(args)
    except (ValueError, OSError, KeyError, TypeError, RuntimeError, EmergencyStop, ET.ParseError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"G1 replay stopped: {error}\n")


if __name__ == "__main__":
    main()
