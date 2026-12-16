"""Load a robot-scoped replay profile without replacing run approval."""

import hashlib
import json
import math
from pathlib import Path
import re

from home_position import load_home_position


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_profile(path, urdf):
    path = Path(path).resolve()
    raw = path.read_bytes()
    doc = json.loads(raw)
    if type(doc.get("version")) is not int or doc["version"] != 1:
        raise ValueError("Unsupported embodiment profile version.")
    for key in ("embodiment", "robot_serial"):
        if not isinstance(doc.get(key), str) or not doc[key].strip():
            raise ValueError(f"Embodiment profile requires {key}.")
    if doc.get("urdf_sha256") != sha256(urdf):
        raise ValueError("Embodiment profile URDF digest does not match.")
    home_ref = doc["home_position"]
    relative_home = Path(home_ref["path"])
    home_path = (path.parent / relative_home).resolve()
    if relative_home.is_absolute() or not home_path.is_relative_to(path.parent):
        raise ValueError("Store the home record inside the embodiment profile folder.")
    home, home_sha = load_home_position(home_path)
    if home_sha != home_ref["sha256"] or any(
        home[key] != doc[key] for key in ("embodiment", "robot_serial", "urdf_sha256")
    ):
        raise ValueError("Home record digest, model, or robot does not match the embodiment profile.")
    emergency = doc["emergency_state"]
    if any(not isinstance(emergency.get(k), str) or not emergency[k].strip() for k in ("name", "action", "readback")):
        raise ValueError("Define the emergency action and independent mode readback.")
    if "executable_sha256" in emergency and not re.fullmatch(r"[a-f0-9]{64}", emergency["executable_sha256"]):
        raise ValueError("Invalid emergency executable digest.")
    if doc.get("scope") == "embodiment":
        raise ValueError("Select an applicable reviewed replay setup profile listed in replay.reviewed_setups.")
    gates = doc["gates"]
    for key in ("command_speed_rad_s", "command_acceleration_rad_s2", "observed_speed_rad_s"):
        value = gates[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Expected a positive finite gate for {key}.")
    return doc, hashlib.sha256(raw).hexdigest(), home_path


def verify_trajectory_gates(trajectory, gates):
    """Evaluate the source plan at its stretched execution timing."""
    speed = gates["command_speed_rad_s"]
    acceleration = gates["command_acceleration_rad_s2"]
    times, targets = trajectory.times, trajectory.targets
    intervals = [b - a for a, b in zip(times, times[1:])]
    if not intervals:
        return
    velocities = [
        tuple((b - a) / dt for a, b in zip(start, end, strict=True))
        for start, end, dt in zip(targets[:-1], targets[1:], intervals, strict=True)
    ]
    if any(abs(value) > speed for row in velocities for value in row):
        raise ValueError("Replay timing exceeds embodiment command speed.")
    zeros = (0.0,) * len(targets[0])
    padded = [zeros, *velocities, zeros]
    elapsed = [intervals[0], *((a + b) / 2 for a, b in zip(intervals, intervals[1:])), intervals[-1]]
    if any(
        abs(b - a) > acceleration * dt
        for left, right, dt in zip(padded[:-1], padded[1:], elapsed, strict=True)
        for a, b in zip(left, right, strict=True)
    ):
        raise ValueError("Replay timing exceeds embodiment command acceleration.")
