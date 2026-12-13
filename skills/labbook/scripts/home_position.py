"""Read a versioned labbook home position by model joint name (radians)."""

import hashlib
import json
import math
import re


def load_home_position(path):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f"Duplicate home-position key: {key}")
            result[key] = value
        return result

    raw = path.read_bytes()
    doc = json.loads(raw, object_pairs_hook=unique)
    if not isinstance(doc, dict) or doc.get("kind") != "home-position" or type(doc.get("version")) is not int or doc["version"] != 1:
        raise ValueError("Expected a version 1 labbook home-position record.")
    for field in ("id", "embodiment", "robot_serial", "captured_at", "source"):
        if not isinstance(doc.get(field), str) or not doc[field].strip():
            raise ValueError(f"Missing home-position field {field}.")
    for field in ("source_sha256", "urdf_sha256"):
        if not re.fullmatch(r"[a-f0-9]{64}", str(doc.get(field, ""))):
            raise ValueError(f"Invalid home-position {field}.")
    joints = doc.get("joint_positions_rad")
    if not isinstance(joints, dict) or not joints or any(
        not name or type(q) not in (int, float) or not math.isfinite(q) for name, q in joints.items()
    ):
        raise ValueError("Home positions must be finite angles keyed by model joint name.")
    return doc, hashlib.sha256(raw).hexdigest()
