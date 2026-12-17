"""Export physical G1 position targets and aligned observations for MuJoCo review."""
import argparse
import csv
import json
import math
from pathlib import Path

from g1_measurement_gate import paired_origin
from g1_replay_capture import digest


def rows(folder, name):
    previous = -1.
    with (folder / f"{name}.jsonl").open() as stream:
        for i, line in enumerate(stream):
            row = json.loads(line)
            stamp = row["elapsed_s"]
            if row["sequence"] != i or not math.isfinite(stamp) or stamp <= previous:
                raise ValueError(f"Invalid {name} order at row {i}")
            previous = stamp
            yield row


def export(folder, output, segment, max_gap_s, measurement=None):
    """Use one contiguous full-authority playback including any intervening pauses."""
    manifest = json.loads((folder / "trace_manifest.json").read_text())
    if manifest["backend"] != "g1_arm_sdk" or manifest["status"] != "closed" or manifest.get("capture_error"):
        raise ValueError("A closed physical replay capture without recording errors is required.")
    if not math.isfinite(max_gap_s) or max_gap_s <= 0:
        raise ValueError("Supply a positive finite maximum measurement gap in seconds.")
    for name in ("source_input.jsonl", "command_trace.jsonl", "observed_trace.jsonl", "robot.urdf", "contracts.json"):
        if digest(folder / name) != manifest["sha256"][name]:
            raise ValueError(f"Capture checksum mismatch for {name}")
    keys = manifest["command_joint_order"]
    slots = [manifest["observed_joint_order"].index(k) for k in keys]
    if slots != manifest["command_slots"] or len(set(slots)) != 14:
        raise ValueError("Invalid recorded command mapping.")
    packets = [r for r in rows(folder, "command_trace") if r["segment_index"] == segment]
    active = [i for i, r in enumerate(packets) if r["phase"] == "replay"]
    if len(active) < 2:
        raise ValueError("No usable playback interval for this segment.")
    measurement_digest = None
    if manifest.get("measurement_id"):
        if measurement is None:
            raise ValueError("Supply --measurement with the independent recording")
        path = measurement / "trace_manifest.json"
        passive = json.loads(path.read_text())
        offset = paired_origin(manifest, passive)
        if (passive["summary"]["body"]["status"] not in ("received", "missing_motor_fields")
                or passive["summary"]["fsm"]["status"] != "received"):
            raise ValueError("Invalid independent body or FSM coverage")
        measurement_digest = digest(path)
        name = "observed_trace.jsonl"
        if digest(measurement / name) != passive["sha256"][name]:
            raise ValueError("Independent observation checksum mismatch")
        observations = (dict(r, elapsed_s=r["elapsed_s"] - offset)
                        for r in rows(measurement, "observed_trace"))
    elif measurement is not None:
        raise ValueError("Legacy controller has no independent measurement identity")
    else:
        observations = rows(folder, "observed_trace")
    left = right = next(observations, None)
    results = []
    initial = None
    max_span = 0.
    for packet in packets[active[0]:active[-1]+1]:
        if packet["arm_weight"] != 1. or packet["phase"] not in ("replay", "pause"):
            raise ValueError("Playback is discontinuous or lacks full arm weight.")
        t = packet["elapsed_s"]
        while right is not None and right["elapsed_s"] < t:
            left, right = right, next(observations, None)
        if right is None or left["elapsed_s"] > t:
            raise ValueError("No measured feedback bracketing a command. Cannot extrapolate.")
        if right["elapsed_s"] == t:
            left = right
        span = right["elapsed_s"] - left["elapsed_s"]
        if span > max_gap_s:
            raise ValueError(f"Feedback gap of {span:g} s at {t:g} s exceeds the requested limit.")
        max_span = max(max_span, span)
        if initial is None:
            initial = left
        u = (t - left["elapsed_s"]) / span if span else 0.
        a, b = left["body_measured_rad"], right["body_measured_rad"]
        measured = [a[i] + u * (b[i] - a[i]) for i in slots]
        target = packet["joint_targets"]
        if len(target) != len(keys) or not all(map(math.isfinite, target + measured)):
            raise ValueError("Invalid target or measured positions.")
        results.append((t, target, measured))
    output.mkdir()
    for field, name in ((1, "commands"), (2, "observed")):
        with (output / f"{name}.csv").open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_s", *keys])
            writer.writerows([row[0], *row[field]] for row in results)
    report = dict(measurement_manifest_sha256=measurement_digest, segment_index=segment, frames=len(results), clock_id=manifest["clock_id"],
                  origin=manifest["origin"], manifest_sha256=digest(folder / "trace_manifest.json"),
                  first_command_s=results[0][0], last_command_s=results[-1][0],
                  initial_observation=initial, observed_joint_order=manifest["observed_joint_order"],
                  alignment="linear interpolation of receipt-time positions at SDK send starts",
                  max_gap_s=max_gap_s, largest_interpolation_span_s=max_span,
                  limitations=["Position-only target replay omits packet gains, feedforward and stock dynamics.",
                               "Host timestamps include transport delays. No delay compensation."])
    (output / "alignment.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--measurement", type=Path)
    parser.add_argument("--segment-index", type=int, default=0)
    parser.add_argument("--max-gap-s", type=float, required=True)
    args = parser.parse_args()
    try:
        report = export(args.bundle, args.output, args.segment_index, args.max_gap_s, args.measurement)
    except (OSError, KeyError, ValueError, IndexError) as error:
        parser.error(str(error))
    print(f"Exported {report['frames']} aligned position frames to {args.output}")
