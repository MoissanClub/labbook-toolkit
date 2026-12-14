"""Describe the extrema of a proposed G1 arm trajectory on its playback clock."""
import math
import re
import xml.etree.ElementTree as ET

import numpy as np

from replay_joint_positions import model_name


def derivatives(times, positions):
    dt = np.diff(times)
    velocity = np.diff(positions, axis=0) / dt[:, None]
    intervals = np.r_[dt[0], (dt[:-1] + dt[1:]) / 2, dt[-1]]
    padded = np.pad(velocity, ((1, 1), (0, 0)))
    acceleration = np.diff(padded, axis=0) / intervals[:, None]
    if not (np.isfinite(velocity).all() and np.isfinite(acceleration).all()):
        raise ValueError("Trajectory rates must be finite.")
    return velocity, acceleration


def palm_motion(urdf, keys, side, before, after, elapsed):
    """Describe motion of the URDF palm origin in the torso frame over the peak interval."""
    joints = ET.parse(urdf).getroot().findall("joint")
    parents = {j.find("child").get("link"): j for j in joints if j.find("child") is not None}
    chain = []
    link = side + "_hand_palm_link"
    while link != "torso_link":
        joint = parents.get(link)
        if joint is None or joint in chain:
            return "Palm direction unavailable for this model."
        chain.append(joint)
        link = joint.find("parent").get("link")

    try:
        from scipy.spatial.transform import Rotation
    except ImportError:
        return "Palm direction unavailable without SciPy."
    points = []
    for angles in (before, after):
        q = dict(zip(map(model_name, keys), angles, strict=True))
        position, rotation = np.zeros(3), np.eye(3)
        for joint in reversed(chain):
            origin = joint.find("origin")
            if origin is not None:
                position += rotation @ np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
                rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
                rotation = rotation @ Rotation.from_euler("xyz", rpy).as_matrix()
            if joint.get("type") != "fixed":
                if joint.get("name") not in q or joint.get("type") not in ("continuous", "revolute"):
                    return "Palm direction unavailable for this model."
                axis_tag = joint.find("axis")
                axis = np.fromstring(axis_tag.get("xyz") if axis_tag is not None else "1 0 0", sep=" ")
                turn = Rotation.from_rotvec(q[joint.get("name")] * axis / np.linalg.norm(axis))
                rotation = rotation @ turn.as_matrix()
        points.append(position)
    forward, left, up = 1000 * (points[1] - points[0]) / elapsed
    outward = left if side == "left" else -left
    components = [(forward, "forward", "back"), (outward, "outward", "inward"), (up, "up", "down")]
    directions = [f"{pos if rate > 0 else neg} ({abs(rate):.1f} mm/s)" for rate, pos, neg in
                  sorted(components, key=lambda item: abs(item[0]), reverse=True) if abs(rate) >= 0.05]
    return ("Palm moving " + " and ".join(directions[:2]) + " relative to the torso."
            if directions else "Palm approximately stationary relative to the torso.")


def peak_rates(times, positions, keys, urdf, stretch, limits, source_start=0.0):
    if not math.isfinite(stretch) or stretch < 1:
        raise ValueError("Stretch must be finite and at least one.")
    t = np.asarray(times) * stretch
    velocity, acceleration = derivatives(t, positions)
    peaks = []
    for field, values in (("max_velocity", velocity), ("max_acceleration", acceleration)):
        i, j = np.unravel_index(np.abs(values).argmax(), values.shape)
        if field == "max_velocity":
            lo, hi = i, i + 1
            at = (t[lo] + t[hi]) / 2
            detail = "Joint angle increasing." if values[i, j] > 0 else "Joint angle decreasing."
            if values[i, j] == 0:
                detail = "Joint angle constant."
        else:
            lo, hi = max(0, i - 1), min(len(t) - 1, i + 1)
            at = t[i]
            prior = velocity[i - 1, j] if i else 0.0
            following = velocity[i, j] if i < len(velocity) else 0.0
            detail = f"Joint velocity {prior:+.4f} to {following:+.4f} rad/s."
        side = "left" if keys[j].startswith("kLeft") else "right"
        peaks.append(dict(field=field, value=float(values[i, j]), limit=limits[field], joint=keys[j],
                          playback_s=float(at), source_s=float(source_start + at / stretch), detail=detail,
                          motion=palm_motion(urdf, keys, side, positions[lo], positions[hi], t[hi] - t[lo])))
    return peaks


def show_peaks(label, stretch, peaks):
    print(f"{label} · planned arm targets at stretch {stretch:g}")
    for peak in peaks:
        rate, unit = ("velocity", "rad/s") if peak["field"] == "max_velocity" else ("acceleration", "rad/s²")
        value, limit = peak["value"], peak["limit"]
        joint = re.sub(r"(?<!^)(?=[A-Z])", " ", peak["joint"][1:-2]).lower()
        difference = abs(value) - limit
        comparison = (f"exceeds by {difference:.6g} {unit} ({100*difference/limit:.2f}%)"
                      if difference > 0 else "within limit")
        print(f"  Peak {rate} {value:+.6g} {unit} · limit {limit:.6g} {unit} · {comparison}")
        print(f"    {joint} at {peak['playback_s']:.2f} s playback ({peak['source_s']:.3f} s source). "
              f"{peak['detail']} {peak['motion']}")
