"""Passive G1 DDS acquisition. No controller, publisher or mode RPC."""
from collections import Counter
from contextlib import ExitStack
from datetime import datetime, timezone
from importlib import metadata as packages
import hashlib
import json
from pathlib import Path
import platform
import shutil
import sys
import math
from queue import Queue, Full
from threading import Thread, Lock, Event
import time

from g1_measurement import (G1Measurement, MOTOR_FIELDS, imu_fields, lowcmd_fields,
                            odometry_fields, arm_sdk_fields, lowstate_envelope)
from g1_measurement_gate import MAX_AGE, MeasurementPublisher
from g1_replay_monitor import SportModeReader
from trace_bundle import host_clock_origin, open_trace_bundle

BODY = tuple(f"k{side}{joint}.q" for side in ("Left", "Right")
             for joint in ("HipPitch", "HipRoll", "HipYaw", "Knee", "AnklePitch", "AnkleRoll")
             ) + ("kWaistYaw.q", "kWaistRoll.q", "kWaistPitch.q") + tuple(
    f"k{side}{joint}.q" for side in ("Left", "Right")
    for joint in ("ShoulderPitch", "ShoulderRoll", "ShoulderYaw", "Elbow",
                  "WristRoll", "WristPitch", "WristYaw"))

TOPICS = dict(fsm="rt/sportmodestate", body="rt/lowstate", torso="rt/secondary_imu",
              lowcmd="rt/lowcmd", arm_sdk="rt/arm_sdk",
              odom="rt/odommodestate", odom_lf="rt/lf/odommodestate")
DECODERS = dict(torso=imu_fields, lowcmd=lowcmd_fields, arm_sdk=arm_sdk_fields,
                odom=odometry_fields,
                odom_lf=odometry_fields)


def sdk(interface, domain):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, LowCmd_, IMUState_
    from g1_replay_mode import SportModeState_

    ChannelFactoryInitialize(domain, interface)
    types = dict(body=LowState_, fsm=SportModeState_, torso=IMUState_, lowcmd=LowCmd_, arm_sdk=LowCmd_)

    def subscribe(key):
        if key in ("odom", "odom_lf"):
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_ as Odometry
            binding = Odometry
        else:
            binding = types[key]
        return ChannelSubscriber(TOPICS[key], binding)
    return subscribe


class Quality:
    """Online counts for delivered packets. Never infer native sensor rates."""
    def __init__(self):
        self.count = 0
        self.first = self.last = None
        self.gap = 0.
        self.details = Counter()
        self.active = set()
        self.previous = None

    def update(self, key, t, row):
        if self.last is None:
            self.first = t
        elif t < self.last:
            raise ValueError(f"{key} receipt time moved backwards")
        else:
            self.gap = max(self.gap, t - self.last)
        self.last = t
        self.count += 1
        d = self.details
        if key == "body":
            tick = row["robot_tick"]
            if self.previous is not None:
                d["repeated_ticks"] += int(tick == self.previous)
                d["advancing_ticks"] += int(tick > self.previous)
                d["backward_ticks"] += int(tick < self.previous)
            else:
                d["first_tick"] = tick
            d["last_tick"] = tick
            self.previous = tick
            for i, values in enumerate(zip(row["body_measured_rad"],
                                           row["body_measured_velocity_rad_s"],
                                           row["body_estimated_torque_nm"], strict=True)):
                if any(values):
                    self.active.add(i)
            for name in MOTOR_FIELDS:
                values = row.get("body_motor", {}).get(name, ())
                width = {"temperature": 2, "sensor": 2, "reserve": 4}.get(name)
                complete = len(values) == 29 and all(
                    isinstance(v, (list, tuple)) and len(v) == width if width
                    else isinstance(v, (int, float)) for v in values)
                d[name + "_complete"] += int(complete)
                if complete:
                    d[name + "_nonzero"] += int(any(map(any, values)) if width else any(values))
            d["populated_slots"] = len(self.active)
            d["fresh_fsm"] += int(row["fsm"]["status"] == "fresh")
        if key in ("body", "torso"):
            quat = row["pelvis_quaternion_wxyz" if key == "body" else "quaternion"]
            d["quaternion_valid"] += int(bool(quat) and len(quat) == 4 and any(quat))
            angles = (tuple(row.get("pelvis_" + axis + "_rad") for axis in ("roll", "pitch", "yaw"))
                      if key == "body" else row.get("rpy"))
            d["rpy"] += int(bool(angles) and len(angles) == 3 and None not in angles)
            for field in ("gyroscope", "accelerometer"):
                d[field] += int(len(row.get(field) or ()) == 3)
        elif key == "fsm":
            pair = (row["fsm_id"], row["fsm_mode"])
            d["transitions"] += int(self.previous is not None and self.previous != pair)
            self.previous = pair
            d[f"{pair[0]}/{pair[1]}"] += 1
        elif key.startswith("odom"):
            d["errors"] += int(row["error_code"] != 0)
            d["vectors_valid"] += int(len(row["position"]) == len(row["velocity"]) == 3)
            d["nonzero"] += int(any(row["position"]) or any(row["velocity"]))
            stamp = row["stamp_sec"], row["stamp_nanosec"]
            if self.previous is not None:
                d["advancing_stamps"] += int(stamp > self.previous)
                d["backward_stamps"] += int(stamp < self.previous)
            self.previous = stamp
        elif key == "arm_sdk":
            weight = row["arm_weight"]
            d["invalid_weights"] += int(not 0 <= weight <= 1)
            d["zero_weight"] += int(weight == 0.)
            d["full_weight"] += int(weight == 1.)
            d["partial_weight"] += int(0. < weight < 1.)
            if self.previous is None:
                d["first_weight"] = weight
            d["last_weight"] = self.previous = weight
        elif key == "lowcmd":
            for name in ("q", "dq", "kp", "kd", "tau"):
                d["leg_" + name + "_nonzero"] += int(any(row["motor_cmd"][name][:12]))

    def report(self, key, end):
        n, d = self.count, self.details
        span = self.last - self.first if n else 0.
        status = "received"
        if not n:
            status = "silent"
        elif span <= 0:
            status = "insufficient"
        elif key == "arm_sdk" and d["invalid_weights"]:
            status = "invalid_weights"
        elif key in ("body", "torso") and any(d[f] != n for f in
                                               ("quaternion_valid", "rpy", "gyroscope", "accelerometer")):
            status = "invalid_imu"
        elif key == "body":
            if (d["populated_slots"] != 29 or not d["advancing_ticks"] or d["backward_ticks"]
                    or not d["fresh_fsm"]):
                status = "invalid_baseline"
            elif any(d[name + "_complete"] != n for name in MOTOR_FIELDS):
                status = "missing_motor_fields"
        elif key.startswith("odom"):
            if d["vectors_valid"] != n or d["errors"] or d["backward_stamps"]:
                status = "invalid_odometry"
            elif not d["nonzero"] or not d["advancing_stamps"]:
                status = "inconclusive_odometry"
        if n and key in ("body", "fsm", "torso") and max(self.gap, end - self.last) > .25:
            status = "stale"
        if key != "arm_sdk" and status == "received" and end >= 1. and span < .8 * end:
            status = "short_coverage"
        return dict(status=status, samples=n, hz=(n-1)/span if span else None,
                    first_s=self.first, last_s=self.last, max_gap_s=self.gap if n > 1 else None,
                    details=dict(d))


class PassiveCapture:
    """Copy packets on receipt, then validate and serialize on a bounded worker."""
    def __init__(self, bundle, files):
        self.bundle, self.files = bundle, files
        self.metrics = {key: Quality() for key in TOPICS}
        self.reader = SportModeReader()
        self.pending = Queue(maxsize=8192)
        self.lock = Lock()
        self.failed = Event()
        self.running = False
        self.publisher = None
        self.errors = []
        self.worker = Thread(target=self.write, name="passive-g1-writer")

    def fail(self, key, exc):
        self.errors.append(f"{key}: {type(exc).__name__}: {exc}")
        self.failed.set()

    def receive(self, key, msg):
        with self.lock:
            if not self.running or self.failed.is_set():
                return
            try:
                if key == "body":
                    value = self.measurement.receive(msg)
                    stamp = value.received
                    value = (value, lowstate_envelope(msg))
                elif key == "fsm":
                    sample = self.reader.receive(msg)
                    stamp = sample.received
                    value = dict(fsm_id=sample.pair[0], fsm_mode=sample.pair[1],
                                 received_unix_ns=sample.unix_ns, task_id=msg.task_id,
                                 task_time=msg.task_time)
                else:
                    stamp = time.monotonic()
                    value = DECODERS[key](msg)
                self.pending.put_nowait((key, stamp - self.begin, value))
            except Full:
                self.fail(key, RuntimeError("writer queue overflow"))
            except Exception as exc:
                self.fail(key, exc)

    def write(self):
        while True:
            item = self.pending.get()
            if item is None:
                return
            key, t, value = item
            try:
                row = value
                if key == "body":
                    sample, envelope = value
                    row = sample.trace_fields(self.begin)
                    row["lowstate"] = envelope
                stats = self.metrics[key]
                if key == "body":
                    self.bundle.write("observed_trace", t, **row)
                else:
                    data = dict(sequence=stats.count, elapsed_s=t, **row)
                    self.files[key].write(json.dumps(data, allow_nan=False) + "\n")
                    if self.publisher and key == "fsm":
                        self.files[key].flush()
                previous = stats.previous
                stats.update(key, t, row)
                if (self.publisher and key == "body" and previous is not None
                        and previous < stats.previous and self.running and not self.failed.is_set()):
                    self.publisher.advance(self.metrics, row, self.begin)
            except Exception as exc:
                self.fail(key, exc)
                return

    def run(self, seconds, wait=None, mode_check=None):
        self.begin = time.monotonic()
        self.worker.start()
        try:
            with self.lock:
                self.begin = time.monotonic()
                self.bundle.manifest.update(host_clock_origin(self.begin))
                self.bundle.manifest["started_utc"] = datetime.now(timezone.utc).isoformat()
                self.measurement = G1Measurement(self.begin, self.reader)
                self.running = True
            if mode_check:
                def read_mode():
                    if self.failed.is_set():
                        raise RuntimeError(self.errors[0])
                    return self.reader()
                mode_check(read_mode)
                self.bundle.manifest["mode_check_s"] = time.monotonic() - self.begin
                self.failed.wait(1.)  # Preserve a post-decision window.
            elif seconds is None:
                import select
                print("Recording · Enter in this terminal closes the recorder only.", flush=True)
                last_report = self.begin
                warned = False
                while not self.failed.is_set():
                    if self.publisher and self.publisher.last is not None and not warned:
                        if time.monotonic() - self.publisher.last > MAX_AGE:
                            self.publisher.stale = True
                            print("WARNING: stale measurement. Follow the reviewed loss procedure.", flush=True)
                            warned = True
                    if time.monotonic() - last_report >= 5.:
                        print("Saved rows", {k: v.count for k, v in self.metrics.items()}, flush=True)
                        last_report = time.monotonic()
                    if select.select([sys.stdin], [], [], .25)[0]:
                        if not sys.stdin.readline():
                            raise EOFError("Recorder terminal closed")
                        break
            else:
                (wait or self.failed.wait)(seconds)
        finally:
            with self.lock:
                self.running = False
                if self.publisher:
                    self.publisher.close()
                end = time.monotonic() - self.begin
            # A failed writer may already have stopped with a full queue.
            while self.worker.is_alive():
                try:
                    self.pending.put(None, timeout=.1)
                    break
                except Full:
                    continue
            self.worker.join()
            self.reader.close()
            self.bundle.manifest.update(duration_s=end, errors=self.errors, summary={
                k: stats.report(k, end) for k, stats in self.metrics.items()})
        if self.errors:
            raise RuntimeError(self.errors[0])


def checksum(path):
    h = hashlib.sha256()
    with path.open("rb") as file:
        for block in iter(lambda: file.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


ASSETS = ("robot.urdf", "scene.mjb", "scene.json", "contract.json", "context.json")


def record(path, interface, domain=0, seconds=10., *, factory=sdk, wait=None,
           expect_arm_sdk=False, assets=None, paired=False, mode_check=None):
    if not interface.strip() or (seconds is not None and
                                 (not math.isfinite(seconds) or not 1 <= seconds <= 3600)):
        raise ValueError("Specify a network interface and 1–3600 seconds or interactive recording")
    assets = assets or {}
    if paired:
        if (factory is not sdk or seconds is not None
                or not {"robot.urdf", "context.json"} <= set(assets)):
            raise ValueError("--paired needs live DDS, --until-enter, --robot-urdf and --context-json")
        expect_arm_sdk = True
    if not set(assets) <= set(ASSETS):
        raise ValueError("Unknown replay asset")
    if "contract.json" in assets and "robot.urdf" in assets:
        expected = json.loads(Path(assets["contract.json"]).read_bytes()).get("urdf_sha256")
        if expected and expected != checksum(Path(assets["robot.urdf"])):
            raise ValueError("Contract and model hashes differ")
    parts = {k: f"observed_trace.{k}.jsonl" for k in TOPICS if k != "body"}
    metadata = dict(backend="g1_passive_dds" if factory is sdk else "synthetic",
                    network_interface=interface, domain_id=domain, requested_s=seconds,
                    observed_joint_order=BODY, command_joint_order=[], topics=TOPICS,
                    observed_partitions=parts, subscription_errors={},
                    expected_arm_sdk=expect_arm_sdk, arm_sdk_publisher="unknown",
                    arm_sdk_joint_order=BODY[15:29], arm_sdk_slots=list(range(15, 29)),
                    arm_weight_slot=29, quaternion_order="wxyz", capture_version=2,
                    observation_elapsed_basis="host_callback_monotonic", python=platform.python_version(),
                    assets=list(assets), missing_assets=sorted(set(ASSETS) - set(assets)),
                    limitations=["DDS receipt does not identify the publisher or prove actuator application",
                                 "Source intent, operator decisions and RPCs require the controller log",
                                 "Support forces, contacts and absolute base pose are unverified"],
                    lowcmd_publisher="unknown", odometry_frame="unverified",
                    joint_position_unit="rad", velocity_unit="rad/s", torque_unit="Nm")
    metadata["packages"] = {}
    for name in ("cyclonedds", "unitree_sdk2py"):
        try:
            metadata["packages"][name] = packages.version(name)
        except packages.PackageNotFoundError:
            metadata["packages"][name] = None
    with open_trace_bundle(path, clock_id="host_monotonic", metadata=metadata) as bundle:
        info = bundle.manifest
        try:
            for name, source in assets.items():
                shutil.copyfile(source, path / name)
                if checksum(path / name) != checksum(Path(source)):
                    raise ValueError(f"Replay asset changed during capture: {name}")
            subscribe = factory(interface, domain)
            with ExitStack() as stack:
                files = {k: stack.enter_context((path / f).open("x")) for k, f in parts.items()}
                capture = PassiveCapture(bundle, files)
                for key in TOPICS:
                    try:
                        sub = subscribe(key)
                        stack.callback(sub.Close)
                        sub.Init(lambda msg, k=key: capture.receive(k, msg))
                    except Exception as exc:
                        info["subscription_errors"][key] = str(exc)
                        if key in ("body", "fsm"):
                            raise
                if info["subscription_errors"]:
                    print("Subscription errors", info["subscription_errors"], flush=True)
                if paired:
                    if "arm_sdk" in info["subscription_errors"]:
                        raise RuntimeError("Paired capture requires the Arm SDK subscription.")
                    capture.publisher = MeasurementPublisher(path, info)
                    stack.callback(capture.publisher.close)
                capture.run(seconds, wait, mode_check)
            info["sha256"] = {name: checksum(path / name) for name in
                              (*info["streams"].values(), *parts.values(), *assets)}
        except BaseException as exc:
            info["failure"] = f"{type(exc).__name__}: {exc}"
            raise
        results = info["summary"]
        for key in info["subscription_errors"]:
            results[key]["status"] = "subscription_error"
        good = {k for k, result in results.items() if result["status"] == "received"}
        arm = results["arm_sdk"]
        info["arm_sdk_active_observed"] = bool(arm["details"].get("full_weight", 0)
                                                or arm["details"].get("partial_weight", 0))
        if "fsm" not in good or results["body"]["status"] not in ("received", "missing_motor_fields"):
            info["outcome"] = "failed_baseline"
        elif ((paired and capture.publisher.last is None) or info.get("measurement_interruptions") or not {"body", "torso", "lowcmd"} <= good or not good.intersection(("odom", "odom_lf"))
              or arm["status"] not in ("silent", "received")
              or (expect_arm_sdk and not info["arm_sdk_active_observed"])):
            info["outcome"] = "partial"
        else:
            info["outcome"] = "coverage_passed"
    return info


def report(info):
    for key, s in info["summary"].items():
        rate = "n/a" if s["hz"] is None else f'{s["hz"]:.1f} Hz'
        gap = "n/a" if s["max_gap_s"] is None else f'{1000*s["max_gap_s"]:.1f} ms'
        print(f'{TOPICS[key]:24} {s["samples"]:6}  {rate:12} max gap {gap:12} {s["status"]}')
    if not info["arm_sdk_active_observed"]:
        print("No positive Arm SDK weight observed. No active command replay can be inferred.")
    print("Recorder result", info["outcome"], "· no motion or controller attribution verified.")
    return {"coverage_passed": 0, "partial": 3, "failed_baseline": 1}[info["outcome"]]


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--network-interface", required=True)
    parser.add_argument("--domain-id", type=int, default=0)
    length = parser.add_mutually_exclusive_group()
    length.add_argument("--seconds", type=float, default=10.)
    length.add_argument("--until-enter", action="store_true", help="Stop recording on Enter in a dedicated terminal")
    parser.add_argument("--paired", action="store_true", help="Provide live evidence for a physical controller")
    parser.add_argument("--expect-arm-sdk", action="store_true", help="Report partial if no active arm traffic")
    for name in ASSETS:
        parser.add_argument("--" + name.replace(".", "-"), dest=name, type=Path,
                            help=f"Archive this run's {name} for offline replay")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    print("READ ONLY · receiving DDS telemetry into", args.output, flush=True)
    if args.until_enter and not sys.stdin.isatty():
        parser.error("--until-enter needs a dedicated interactive terminal")
    print("The Arm SDK subscriber can count as a DDS match. Check the robot receiver independently.", flush=True)
    assets = {name: vars(args)[name] for name in ASSETS if vars(args)[name]}
    return report(record(args.output, args.network_interface, args.domain_id,
                         None if args.until_enter else args.seconds,
                         expect_arm_sdk=args.expect_arm_sdk, assets=assets, paired=args.paired))


if __name__ == "__main__":
    raise SystemExit(main())
