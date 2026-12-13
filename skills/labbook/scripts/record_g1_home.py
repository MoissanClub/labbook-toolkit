"""Create an immutable G1-29 labbook home-position record from a read-only capture."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
from statistics import median

from replay_joint_positions import model_name

BODY_JOINTS = {
    f"{side}_{joint}_joint"
    for side in ("left", "right")
    for joint in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll",
                  "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll",
                  "wrist_pitch", "wrist_yaw")
} | {"waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"}


def record(feedback, contract, captured_at, output):
    raw = feedback.read_bytes()
    report = json.loads(raw)
    contract_raw = contract.read_bytes()
    config = json.loads(contract_raw)
    if (report.get("status") != "software_checks_passed" or report.get("backend") != "hardware"
            or report.get("phase") != "read-only" or report.get("motion_enabled") is not False
            or report.get("contract_sha256") != hashlib.sha256(contract_raw).hexdigest()
            or report.get("urdf_sha256") != config.get("urdf_sha256")):
        raise ValueError("Expected a passed physical read-only capture and its matching contract.")
    if datetime.fromisoformat(captured_at).utcoffset() is None:
        raise ValueError("Include a timezone in the capture timestamp.")
    samples = report["samples"]
    if not samples or not config.get("robot_serial"):
        raise ValueError("Capture requires joint samples and a robot serial in the contract.")
    positions = {}
    for row in samples:
        observed = {model_name(k): v for k, v in row["observation"].items() if k.endswith(".q")}
        if set(observed) != BODY_JOINTS:
            raise ValueError("Expected a consistent set of 29 G1 body joints.")
        for name, value in observed.items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"Invalid measured angle for {name}.")
            positions.setdefault(name, []).append(value)
    result = dict(kind="home-position", version=1, id=output.stem, embodiment="g1_29",
                  robot_serial=config["robot_serial"], urdf_sha256=config["urdf_sha256"],
                  captured_at=captured_at, source=os.path.relpath(feedback.resolve(), output.parent.resolve()),
                  source_sha256=hashlib.sha256(raw).hexdigest(), estimation="per-joint sample median",
                  sample_count=len(samples), sample_span_s=samples[-1]["elapsed_s"]-samples[0]["elapsed_s"],
                  max_joint_span_rad=max(max(values)-min(values) for values in positions.values()),
                  joint_positions_rad={name:median(values) for name, values in positions.items()})
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x") as stream:
        stream.write(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--feedback", required=True, type=Path)
    parser.add_argument("--contract", required=True, type=Path)
    parser.add_argument("--captured-at", help="ISO timestamp with timezone; defaults to the PC2 feedback filename timestamp")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    captured_at = args.captured_at
    if not captured_at:
        stamp = re.fullmatch(r"feedback\.(\d{19})\.json", args.feedback.name)
        if not stamp:
            parser.error("Supply --captured-at for a renamed report.")
        captured_at = datetime.fromtimestamp(int(stamp[1])/1e9, timezone.utc).isoformat()
    print(json.dumps(record(args.feedback, args.contract, captured_at, args.output), indent=2))
