#!/usr/bin/env python3
"""Prepare a timestamped arm trace for the reviewed Unitree G1-29 executor."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import runpy
import sys
import xml.etree.ElementTree as ET

from replay_joint_positions import load_trace, model_name
from g1_replay_session import EmergencyStop, EnglishAnnouncements, keyboard, run, speech_program

ARM_KEYS = tuple(
    f"k{side}{joint}.q"
    for side in ("Left", "Right")
    for joint in ("ShoulderPitch", "ShoulderRoll", "ShoulderYaw", "Elbow", "WristRoll", "WristPitch", "WristYaw")
)
SDK_REVISION = "39e02d7d2f2bc06353683a612ccca5b82733ea40"
SDK_FILES = (
    "src/lerobot/robots/unitree_g1/g1_arm_sdk.py",
    "examples/unitree_g1/validate_arm_sdk.py",
)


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


def trace_data(path, label, reference):
    if path.suffix.lower() != ".csv" or (reference is not None and reference.suffix.lower() != ".csv"):
        raise ValueError("Prepare expects a command CSV and, when needed, an observed-position CSV.")
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        fieldnames = reader.fieldnames or []
        if all(f"command:{k}" in fieldnames for k in ARM_KEYS):
            if reference is not None:
                raise ValueError("The combined CSV already supplies a published observation.")
            if len(fieldnames) != len(set(fieldnames)):
                raise ValueError("CSV column names must be unique.")
            rows = list(reader)
            if not rows:
                raise ValueError("Empty combined CSV.")
            frames = [
                (float(row["source_time_s"]), checked_values({k: row[f"command:{k}"] for k in ARM_KEYS}))
                for row in rows
            ]
            start = checked_values({k: rows[0][f"published_observed:{k}"] for k in ARM_KEYS})
            return frames, start
    if reference is None:
        raise ValueError("A command CSV needs --reference with an observed starting sample.")
    columns, rows = load_trace(path, label if "segment" in fieldnames else None)
    with reference.open(newline="") as stream:
        reference_fields = csv.DictReader(stream).fieldnames or []
    ref_columns, ref_rows = load_trace(reference, label if "segment" in reference_fields else None)
    if not math.isclose(rows[0][0], ref_rows[0][0], rel_tol=0, abs_tol=1e-9):
        raise ValueError("Command and observed traces start at different timestamps.")
    frames = [(stamp, checked_values(dict(zip(columns, values)))) for stamp, values in rows]
    return frames, checked_values(dict(zip(ref_columns, ref_rows[0][1])))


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


def check_plan(plan, label, urdf):
    if (
        plan["version"] != 1 or plan["kind"] != "trajectories"
        or plan["profile"]["embodiment"] != "g1_29"
        or plan["profile"]["urdf_sha256"] != digest(urdf.read_bytes())
    ):
        raise ValueError("Replay plan version, embodiment, or URDF digest does not match.")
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
    frames, initial = trace_data(args.trace, args.label, args.reference)
    first_time = frames[0][0]
    rows = [
        {"time_s": timestamp - first_time, "action": dict(zip(ARM_KEYS, values))}
        for timestamp, values in frames
    ]
    rows[0]["measured"] = initial
    plan = {
        "version": 1,
        "kind": "trajectories",
        "profile": {"embodiment": "g1_29", "urdf_sha256": digest(args.urdf.read_bytes())},
        "segments": {args.label: rows},
        "provenance": {
            "trace_sha256": digest(args.trace.read_bytes()),
            "reference_sha256": digest(args.reference.read_bytes()) if args.reference else None,
            "source_start_time_s": first_time,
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


def execute(args):
    raw = args.plan.read_bytes()
    times, initial, positions = check_plan(json.loads(raw), args.label, args.urdf)
    contract_raw = args.contract.read_bytes()
    contract = json.loads(contract_raw)
    if contract.get("reviewed") is not True or contract.get("replay_plan_sha256") != digest(raw):
        raise ValueError("The reviewed hardware contract must identify this exact plan by SHA-256.")
    if contract.get("urdf_sha256") != digest(args.urdf.read_bytes()):
        raise ValueError("The reviewed contract must identify this exact URDF by SHA-256.")
    if args.output.exists() or args.output.is_symlink() or not args.output.parent.is_dir():
        raise ValueError("Choose a new output filename inside an existing directory.")
    damp = damping_action(contract, args.damping_command.resolve(strict=True))
    sdk = verify_checkout(args.sdk_checkout, SDK_REVISION, SDK_FILES)
    sys.path.insert(0, str(sdk / "src"))
    import numpy as np
    from lerobot.robots.unitree_g1 import g1_arm_sdk

    if Path(g1_arm_sdk.__file__).resolve() != (sdk / SDK_FILES[0]).resolve():
        raise ValueError("Python did not load the reviewed Arm SDK checkout.")
    if tuple(g1_arm_sdk.ARM_KEYS) != ARM_KEYS:
        raise ValueError("The reviewed Arm SDK joint order does not match this tool.")
    validation = runpy.run_path(str(sdk / SDK_FILES[1]))
    cfg = validation["validate_contract"](contract, args.urdf, True)
    times = np.asarray(times) * args.stretch
    points = np.asarray(positions)
    initial = np.asarray(initial)
    if not np.isfinite(times).all() or np.any(points < cfg.lower) or np.any(points > cfg.upper):
        raise ValueError("Replay exceeds reviewed timing or joint limits.")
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
    announce = EnglishAnnouncements(voice)
    with keyboard() as poll, args.output.open("x", buffering=1) as log:
        log.write(json.dumps({
            "event": "header", "plan_sha256": digest(raw), "contract_sha256": digest(contract_raw),
            "label": args.label, "stretch": args.stretch, "joint_order": ARM_KEYS,
            "damping_command_sha256": contract["emergency_damping"]["sha256"],
        }) + "\n")
        robot = g1_arm_sdk.G1ArmSDK(cfg)
        run(robot, cfg, ARM_KEYS, times, points, initial, poll, log, damp, announce, args.stretch)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    for name in ("prepare", "execute"):
        mode = modes.add_parser(name)
        mode.add_argument("--label", required=True, help="Exact segment label")
        mode.add_argument("--urdf", type=Path, required=True)
        mode.add_argument("--output", type=Path, required=True, help="A new output file")
    modes.choices["prepare"].add_argument("--trace", type=Path, required=True)
    modes.choices["prepare"].add_argument("--reference", type=Path)
    command = modes.choices["execute"]
    command.add_argument("--plan", type=Path, required=True)
    command.add_argument("--contract", type=Path, required=True)
    command.add_argument("--sdk-checkout", type=Path, required=True)
    command.add_argument("--stretch", type=float, default=5.0, help="Duration multiplier (default 5; fastest 1)")
    command.add_argument("--damping-command", type=Path, required=True, help="Reviewed robot-host executable that requests Damping mode")
    command.add_argument("--enable-motion", action="store_true", required=True)
    args = parser.parse_args()
    if args.mode == "execute" and (not math.isfinite(args.stretch) or args.stretch < 1):
        parser.error("--stretch must be finite and at least 1.")
    try:
        (prepare if args.mode == "prepare" else execute)(args)
    except (ValueError, OSError, KeyError, TypeError, RuntimeError, EmergencyStop, ET.ParseError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"G1 replay stopped: {error}\n")


if __name__ == "__main__":
    main()
