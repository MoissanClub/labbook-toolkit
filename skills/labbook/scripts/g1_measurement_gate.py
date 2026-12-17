"""Local Linux pairing of a physical controller with an independent DDS writer."""
import hashlib
import json
import os
from pathlib import Path
import time
import uuid

from trace_bundle import host_clock_origin

MAX_AGE = .25
STATUS = "measurement_status.json"
LOCK = ".measurement.lock"


class MeasurementUnavailable(RuntimeError):
    pass


def boot_id():
    boot = host_clock_origin(time.monotonic()).get("boot_sha256")
    if not boot:
        raise MeasurementUnavailable("Pairing requires a shared Linux boot clock.")
    return boot


class MeasurementPublisher:
    """Only the passive writer advances readiness, after persisting body and FSM."""
    def __init__(self, path, info):
        import fcntl

        context = json.loads((path / "context.json").read_text())
        for field in ("robot_serial", "receiver_evidence", "setup", "simulation_assets_or_gaps"):
            if not isinstance(context.get(field), str) or not context[field].strip():
                raise ValueError(f"Missing paired context field {field}")
        self.path = path
        self.identity = dict(measurement_id=uuid.uuid4().hex, boot_sha256=boot_id(),
                             network_interface=info["network_interface"], domain_id=info["domain_id"],
                             robot_serial=context["robot_serial"],
                             urdf_sha256=hashlib.sha256((path / "robot.urdf").read_bytes()).hexdigest())
        info.update(self.identity, measurement_interruptions=0)
        self.info = info
        self.last = None
        self.stale = False
        self.lock = (path / LOCK).open("x")
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def advance(self, metrics, row, begin):
        body, fsm = metrics["body"], metrics["fsm"]
        if (fsm.count < 2 or fsm.last is None or row["fsm"]["status"] != "fresh"
                or body.details["populated_slots"] != 29
                or not body.details["advancing_ticks"] or body.details["backward_ticks"]
                or len(row.get("pelvis_quaternion_wxyz") or ()) != 4
                or not any(row["pelvis_quaternion_wxyz"])
                or any(row.get(f"pelvis_{a}_rad") is None for a in ("roll", "pitch", "yaw"))
                or any(len(row.get(k) or ()) != 3 for k in ("gyroscope", "accelerometer"))):
            return
        stamp = begin + min(body.last, fsm.last)
        if time.monotonic() - stamp > MAX_AGE:
            return
        if self.last is not None:
            if stamp - self.last < .05:
                return
            if self.stale or stamp - self.last > MAX_AGE:
                self.stale = False
                self.info["measurement_interruptions"] += 1
                print("Measurement interrupted. Review required.", flush=True)
        data = dict(**self.identity, stamp=stamp, interruptions=self.info["measurement_interruptions"])
        tmp = self.path / ".measurement.tmp"
        tmp.write_text(json.dumps(data, allow_nan=False))
        tmp.replace(self.path / STATUS)
        if self.last is None:
            print("Measurement ready", self.identity["measurement_id"], flush=True)
        self.last = stamp

    def close(self):
        self.lock.close()


class PairedMeasurement:
    """Read only at startup, before activation and after cleanup. Never issue commands."""
    def __init__(self, cfg, contract):
        location = os.environ.get("LABBOOK_MEASUREMENT")
        if not location:
            raise MeasurementUnavailable("Start g1_telemetry.py --paired and set LABBOOK_MEASUREMENT.")
        self.path = Path(location).absolute()
        self.expected = dict(boot_sha256=boot_id(), network_interface=cfg.network_interface,
                             domain_id=cfg.domain_id, robot_serial=contract["robot_serial"],
                             urdf_sha256=contract["urdf_sha256"])
        self.expected["measurement_id"] = self.check()
        try:
            with (self.path / "controller_claim.json").open("x") as claim:
                json.dump(self.expected, claim)
        except OSError as error:
            raise MeasurementUnavailable("Use a fresh writable recording per attempt.") from error

    def check(self):
        import fcntl

        try:
            data = json.loads((self.path / STATUS).read_text())
            with (self.path / LOCK).open() as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
                except BlockingIOError:
                    pass
                else:
                    raise MeasurementUnavailable("Independent measurement has stopped.")
            if (not data["measurement_id"] or data["interruptions"] != 0
                    or not 0 <= time.monotonic() - data["stamp"] <= MAX_AGE
                    or any(data.get(k) != v for k, v in self.expected.items())):
                raise MeasurementUnavailable("Stale, interrupted or mismatched independent measurement.")
            return data["measurement_id"]
        except (OSError, ValueError, TypeError, KeyError) as error:
            raise MeasurementUnavailable(f"Independent measurement unavailable: {error}") from error


def paired_origin(controller, passive):
    """Verify closed observation identity before mapping controller time into passive time."""
    if (passive["status"] != "closed" or passive["backend"] != "g1_passive_dds"
            or not passive.get("measurement_id") or passive.get("measurement_interruptions") != 0
            or controller.get("measurement_error") or not passive.get("boot_sha256")
            or passive["clock_id"] != "host_monotonic"
            or any(controller[k] != passive[k] for k in (
                "clock_id", "measurement_id", "boot_sha256", "network_interface", "domain_id",
                "robot_serial", "urdf_sha256", "observed_joint_order"))):
        raise ValueError("Independent measurement incomplete or mismatched")
    offset = controller["host_monotonic_origin_s"] - passive["host_monotonic_origin_s"]
    if not 0 <= offset <= passive["duration_s"]:
        raise ValueError("Controller origin is outside the independent measurement")
    return offset
