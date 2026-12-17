"""Check a passive G1 capture and export position traces offline. Never contacts DDS."""
import argparse
import csv
from itertools import zip_longest
import json
import math
from pathlib import Path
import struct

from g1_measurement_gate import paired_origin
from g1_telemetry import ASSETS, BODY, TOPICS, checksum
from trace_bundle import STREAMS


def rows(path, count):
    previous = -1.
    n = 0
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            stamp = row["elapsed_s"]
            if row["sequence"] != n or not math.isfinite(stamp) or stamp < 0 or stamp <= previous:
                raise ValueError(f"Invalid order in {path.name} at row {n}")
            previous = stamp
            n += 1
            yield row
    if count != n:
        raise ValueError(f"Row count mismatch in {path.name}")


def command_signature(row):
    # Python targets can have more precision than the DDS float32 wire format.
    result = [row["mode_pr"], row["mode_machine"], row["arm_weight"]]
    for name in ("joint_targets", "target_velocities_rad_s", "feedforward_torques_nm", "kp", "kd"):
        if len(row[name]) != 14:
            raise ValueError("Expected 14 arm joints")
        result.extend(row[name])
    if not all(map(math.isfinite, result)):
        raise ValueError("Invalid command value")
    return struct.pack("<BB71f", *result)


def compare_controller(folder, root, meta):
    """Compare payload order without assuming identical clocks or assigning a publisher."""
    controller = json.loads((folder / "trace_manifest.json").read_text())
    paired = controller.get("measurement_id") or meta.get("measurement_id")
    if paired:
        paired_origin(controller, meta)
        if not {"source_input.jsonl", "command_trace.jsonl", "observed_trace.jsonl"} <= set(controller.get("sha256", {})):
            raise ValueError("Missing controller trace checksums")
    if controller["command_joint_order"] != list(BODY[15:]):
        raise ValueError("Controller arm order differs from the G1-29 mapping")
    hashes = {p.name: checksum(p) for p in folder.iterdir() if p.is_file()}
    for name, expected in controller.get("sha256", {}).items():
        if hashes.get(name) != expected:
            raise ValueError(f"Controller hash mismatch for {name}")
    for name in ("source_input", "observed_trace", "command_trace"):
        if name + ".jsonl" not in hashes:
            raise ValueError(f"Missing controller file {name}")
    sent = rows(folder / "command_trace.jsonl", controller["sample_counts"]["command_trace"])
    seen = rows(root / "observed_trace.arm_sdk.jsonl", meta["summary"]["arm_sdk"]["samples"])
    common = (meta.get("boot_sha256") and meta["boot_sha256"] == controller.get("boot_sha256")
              and controller["clock_id"] == "host_monotonic" and "host_monotonic_origin_s" in controller)
    mismatch = None
    compared = 0
    min_delay = max_delay = None
    for i, (issued, observed) in enumerate(zip_longest(sent, seen)):
        if issued is None or observed is None or command_signature(issued) != command_signature(observed):
            if mismatch is None:
                mismatch = i
            continue
        compared += 1
        if common:
            delay = ((meta["host_monotonic_origin_s"] + observed["elapsed_s"]) -
                     (controller["host_monotonic_origin_s"] + issued["elapsed_s"]))
            min_delay = delay if min_delay is None else min(min_delay, delay)
            max_delay = delay if max_delay is None else max(max_delay, delay)
    equal = mismatch is None and compared > 0
    return dict(measurement_id=paired, controller_status=controller["status"], controller_files_sha256=hashes,
                controller_packets=controller["sample_counts"]["command_trace"],
                observed_packets=meta["summary"]["arm_sdk"]["samples"],
                first_divergent_index=mismatch, same_ordered_arm_payloads=equal,
                send_to_receipt_s=[min_delay, max_delay] if common and equal else None,
                note="Order comparison only. Repeated payloads can be ambiguous. Retain both original bundles.")


def review(root, output, controller=None):
    manifest = root / "trace_manifest.json"
    info = json.loads(manifest.read_text())
    if (info["status"] != "closed" or info.get("errors") or info.get("capture_version") != 2
            or info["clock_id"] != "host_monotonic" or info["observed_joint_order"] != list(BODY)
            or info["arm_sdk_joint_order"] != list(BODY[15:]) or info["arm_weight_slot"] != 29):
        raise ValueError("Need a closed, intact G1 passive capture with the expected mapping")
    files = {name + ".jsonl" for name in STREAMS}
    files.update(f"observed_trace.{k}.jsonl" for k in TOPICS if k != "body")
    files.update(k for k in ASSETS if k in info["assets"])
    if files != set(info["sha256"]) or any(checksum(root / k) != info["sha256"][k] for k in files):
        raise ValueError("Capture file set or checksum mismatch")
    body = info["summary"]["body"]
    if body["status"] not in ("received", "missing_motor_fields"):
        raise ValueError("Body feedback failed baseline quality checks")
    report = dict(manifest_sha256=checksum(manifest), capture_outcome=info["outcome"],
                  backend=info["backend"], missing_assets=info["missing_assets"],
                  receipt_clock=info["clock_id"], first_active_arm_s=None,
                  limitations=info["limitations"] + [
                      "CSV is a position-only view. Use the original packets for gains, torque, mode and authority.",
                      "Full weight does not identify playback phase. Inspect the controller event log.",
                      "Matching payload order does not establish robot acceptance or completeness upstream."])
    if controller is not None:
        report["comparison"] = compare_controller(controller, root, info)
    arms = rows(root / "observed_trace.arm_sdk.jsonl", info["summary"]["arm_sdk"]["samples"])
    output.mkdir(mode=0o700)
    segments = []
    writer = None
    handle = None
    try:
        for packet in arms:
            command_signature(packet)
            w = packet["arm_weight"]
            if not 0 <= w <= 1:
                raise ValueError("Invalid authority weight")
            t = packet["elapsed_s"]
            if w > 0 and report["first_active_arm_s"] is None:
                report["first_active_arm_s"] = t
            if w != 1:
                if handle:
                    handle.close()
                    handle = None
                continue
            if not handle:
                name = f"arm-full-weight-{len(segments):03d}.csv"
                handle = (output / name).open("x", newline="")
                writer = csv.writer(handle)
                writer.writerow(["time_s", *BODY[15:]])
                segments.append(dict(path=name, first_s=t, count=0))
            writer.writerow([t, *packet["joint_targets"]])
            segments[-1]["last_s"] = t
            segments[-1]["count"] += 1
    finally:
        if handle:
            handle.close()
    report["full_weight_windows"] = segments
    initial = None
    first_active = report["first_active_arm_s"]
    with (output / "observed.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", *BODY])
        for sample in rows(root / "observed_trace.jsonl", body["samples"]):
            q = sample["body_measured_rad"]
            if len(q) != 29 or not all(map(math.isfinite, q)):
                raise ValueError("Invalid measured positions")
            t = sample["elapsed_s"]
            writer.writerow([t, *q])
            if (first_active is None and initial is None) or (first_active is not None and t <= first_active):
                initial = sample
    report["initial_observation"] = initial
    report["pre_command_age_s"] = (first_active - initial["elapsed_s"]
                                    if first_active is not None and initial is not None else None)
    report["active_start_bracketed"] = (first_active is not None and initial is not None
                                         and body["last_s"] >= first_active)
    (output / "review.json").write_text(json.dumps(report, allow_nan=False, indent=2) + "\n")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--controller", type=Path)
    args = parser.parse_args(argv)
    result = review(args.bundle, args.output, args.controller)
    print("Offline review saved to", args.output, "· full-weight windows:", len(result["full_weight_windows"]))
    if args.controller:
        comparison = result["comparison"]
        print("Same ordered arm payloads:", comparison["same_ordered_arm_payloads"])
        if (not comparison["same_ordered_arm_payloads"] or comparison["controller_status"] != "closed"
                or not result["active_start_bracketed"] or result["capture_outcome"] != "coverage_passed"):
            return 2


if __name__ == "__main__":
    main()
