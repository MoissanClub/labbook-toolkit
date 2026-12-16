"""Trace formats and target scheduling shared by simulation and hardware replay."""

from bisect import bisect_right
import csv
import json
import math
import re


def load_trace(path, segment):
    if path.suffix.lower() == ".json":
        plan = json.loads(path.read_text())
        segments = plan["segments"]
        if segment is None and len(segments) == 1:
            segment = next(iter(segments))
        if segment not in segments:
            raise ValueError("Select a segment: " + ", ".join(segments))
        frames = segments[segment]
        columns = list(frames[0]["action"]) if frames else []
        rows = [(frame["time_s"], frame["action"]) for frame in frames]
    else:
        with path.open(newline="") as stream:
            reader = csv.DictReader(stream)
            names = reader.fieldnames or []
            if "time_s" not in names or len(set(names)) != len(names):
                raise ValueError("CSV requires unique columns and a time_s column.")
            columns = [name for name in names if name not in {"segment", "sequence", "time_s"}]
            records = list(reader)
        if any(None in row for row in records):
            raise ValueError("CSV rows contain extra fields.")
        if "segment" in names:
            segments = sorted({row["segment"] or "" for row in records})
            if segment is None and len(segments) == 1:
                segment = segments[0]
            if segment not in segments:
                raise ValueError("Select a segment: " + ", ".join(segments))
            records = [row for row in records if row["segment"] == segment]
        elif segment is not None:
            raise ValueError("--segment requires a segment column or a JSON trajectory plan.")
        rows = [(row["time_s"], {name: row[name] for name in columns}) for row in records]

    if not rows or not columns or any(not name.strip() for name in columns):
        raise ValueError("The trace needs at least one frame and one named joint.")
    frames = []
    for index, (timestamp, positions) in enumerate(rows, start=1):
        if set(positions) != set(columns):
            raise ValueError(f"Frame {index} has a different set of joints.")
        values = tuple(float(positions[name]) for name in columns)
        stamp = float(timestamp)
        if not all(math.isfinite(value) for value in (stamp, *values)):
            raise ValueError(f"Frame {index} contains a non-finite timestamp or position.")
        if frames and stamp <= frames[-1][0]:
            raise ValueError(f"Timestamps must increase strictly (frame {index}).")
        frames.append((stamp, values))
    if not math.isfinite(frames[-1][0] - frames[0][0]):
        raise ValueError("Trace duration must be finite.")
    return columns, frames


def model_name(column):
    name = column.removesuffix(".q")
    if re.fullmatch(r"k(?:(?:Left|Right)(?:Shoulder(?:Pitch|Roll|Yaw)|Elbow|Wrist(?:Roll|Pitch|Yaw)|Hip(?:Pitch|Roll|Yaw)|Knee|Ankle(?:Pitch|Roll))|Waist(?:Pitch|Roll|Yaw))", name):
        return re.sub(r"(?<!^)(?=[A-Z])", "_", name[1:]).lower() + "_joint"
    return name


def load_reference(path, segment, columns, frames):
    reference_columns, reference = load_trace(path, segment)
    if set(reference_columns) != set(columns):
        raise ValueError("The reference and command traces must name the same joints.")
    if len(reference) != len(frames):
        raise ValueError("Reference frame count differs from the commands. Align and record both streams first.")
    order = [reference_columns.index(name) for name in columns]
    aligned = []
    for index, ((timestamp, _), (reference_time, values)) in enumerate(zip(frames, reference), start=1):
        if not math.isclose(timestamp, reference_time, rel_tol=0, abs_tol=1e-9):
            raise ValueError(f"Reference timestamp differs at frame {index}. Align and record both streams first.")
        aligned.append(tuple(values[column] for column in order))
    return aligned


def load_combined_trace(path, stream, joints):
    """Read an explicit position stream in the caller's named joint order."""
    with path.open(newline="") as stream_file:
        reader = csv.DictReader(stream_file)
        names = reader.fieldnames or []
        required = {"source_time_s", *(f"{stream}:{joint}" for joint in joints)}
        missing = sorted(required.difference(names))
        if missing:
            raise ValueError(
                f"Combined trace must contain source_time_s and all {stream} arm joints; "
                f"missing: {', '.join(missing)}"
            )
        if len(names) != len(set(names)):
            raise ValueError("CSV column names must be unique.")
        frames = [
            (float(row["source_time_s"]), [float(row[f"{stream}:{joint}"]) for joint in joints])
            for row in reader
        ]
    if not frames:
        raise ValueError("Empty combined CSV.")
    ReplayTrajectory(frames)
    return frames


class ReplayTrajectory:
    """Map elapsed execution time to an ordered set of joint targets."""

    def __init__(self, frames, *, stretch=1.0):
        if not math.isfinite(stretch) or stretch < 1:
            raise ValueError("Stretch must be finite and at least 1.")
        source, targets = zip(*frames)
        self.times = tuple((value - source[0]) * stretch for value in source)
        self.targets = tuple(tuple(values) for values in targets)
        self.stretch = stretch
        if not all(math.isfinite(t) for t in self.times) or any(
            b <= a for a, b in zip(self.times, self.times[1:])
        ):
            raise ValueError("Replay timestamps must be finite and strictly increasing.")
        width = len(self.targets[0])
        if not width or any(len(row) != width or not all(map(math.isfinite, row)) for row in self.targets):
            raise ValueError("Replay targets must have a consistent joint count and finite values.")

    @property
    def duration(self):
        return self.times[-1]

    def target_at(self, elapsed_s, *, interpolate=True):
        if elapsed_s <= 0:
            return self.targets[0]
        if elapsed_s >= self.duration:
            return self.targets[-1]
        left = bisect_right(self.times, elapsed_s) - 1
        if not interpolate:
            return self.targets[left]
        t0, t1 = self.times[left:left + 2]
        fraction = (elapsed_s - t0) / (t1 - t0)
        return tuple(a + fraction * (b - a) for a, b in zip(self.targets[left], self.targets[left + 1], strict=True))

    def source_elapsed(self, elapsed_s):
        return min(max(elapsed_s, 0), self.duration) / self.stretch
