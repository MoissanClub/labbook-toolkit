#!/usr/bin/env python3
"""Read-only labbook navigation and layout checks. Requires Python 3.10+ and PyYAML."""
import argparse
from datetime import date, datetime, time, timedelta, timezone
import json
import os
from pathlib import Path
import re
from zoneinfo import ZoneInfo

try:
    import yaml
except ImportError:
    raise SystemExit("Use the lab Python environment with PyYAML installed (python3 -m pip install PyYAML).")


KINDS = ("physical", "simulation")
PLAN_STATES = ("draft", "ready", "in_progress", "blocked", "completed", "superseded")
SESSION_STATES = ("active", "capturing", "review_pending", "reviewed", "closed")
LEGACY_TIMES = ("start_time_pc2_filename", "launch_file_time", "launch_filename_time",
                "launch_file_time_approx", "launch_clock_from_filename", "launch_time_from_pc2_filename")


def require(condition, path, message):
    if not condition:
        raise ValueError(f"{path}: {message}")


def read(path):
    text = path.read_text(encoding="utf-8")
    value = json.loads(text) if path.suffix == ".json" else yaml.safe_load(text)
    require(isinstance(value, dict), path, "expected a mapping")
    return value


def records(root, section):
    folder = root / (section + "s")
    if not folder.exists():
        return
    for path in sorted(folder.iterdir()):
        if not path.is_dir() or path.name.startswith("."):
            continue
        other = "plan" if section == "session" else "session"
        require(not any((path / (other + ext)).exists() for ext in (".yaml", ".md")),
                path, f"move {other} to {other}s/")
        if section == "session" and (path / "archive.yaml").exists():
            require(not (path / "session.yaml").exists() and read(path / "archive.yaml").get("purpose"),
                    path, "archive needs a purpose and cannot also be a session")
            continue
        doc = read(path / (section + ".yaml"))
        require((path / (section + ".md")).is_file(), path, f"missing {section}.md")
        require(re.fullmatch(section.upper() + r"-[A-Za-z0-9_-]+", doc.get("id", "")), path, "invalid ID")
        yield path, doc


def window(stamp, session, path):
    """An imprecise date can overlap timed records. Do not manufacture a winner."""
    if stamp is None:
        zone = ZoneInfo(session["timezone"])
        day = date.fromisoformat(str(session["date"]))
        start = datetime.combine(day, time.min, zone)
        return start, start + timedelta(days=1) - timedelta(microseconds=1), str(day)
    dt = datetime.fromisoformat(str(stamp).replace("Z", "+00:00"))
    require(dt.tzinfo is not None, path, "start time needs a UTC offset")
    utc = dt.astimezone(timezone.utc)
    return utc, utc, dt.isoformat()


def executions(folder, session):
    legacy = {}
    for kind, ids in session.get("legacy_run_kinds", {}).items():
        require(kind in KINDS, folder, "invalid legacy environment")
        for key in ids:
            require(key in session.get("runs", []) and key not in legacy, folder, f"invalid mapping {key}")
            legacy[key] = kind

    for item in session.get("activities", []):
        path = folder / item["record"]
        require(path.resolve().is_relative_to(folder.resolve()) and path.is_file(), path, "missing activity evidence")
        stamp = None if item.get("date_only") is True else item["started_at"]
        require(stamp or item.get("date_only") is True, path, "missing activity time")
        yield item["kind"], stamp, path, None, item["summary"]

    ids = session.get("runs", [])
    for path in (folder / "runs").glob("RUN-*"):
        if path.suffix in (".yaml", ".json"):
            require(path.stem in ids, path, "register run ID in session.yaml")
    for key in ids:
        require(re.fullmatch(r"RUN-[A-Za-z0-9_-]+", key), folder, "invalid run ID")
        locations = [folder / "runs"]
        if key in legacy:
            locations.append(folder)
        files = [d / (key + ext) for d in locations for ext in (".yaml", ".json")
                 if (d / (key + ext)).is_file()]
        require(len(files) == 1, folder, f"expected one run record for {key}")
        path, run = files[0], read(files[0])
        require(run["id"] == key and run.get("session", session["id"]) == session["id"],
                path, "run identity mismatch")
        stamp = run.get("start_time")
        if key in legacy:
            kind = legacy[key]
            stamp = stamp or next((run[k] for k in LEGACY_TIMES if run.get(k)), None)
        else:
            kind = run["environment"]["type"]
            require(stamp and run.get("session") == session["id"], path, "missing session or start_time")
        yield kind, stamp, path, key, run.get("outcome", "unknown")


def scan(root):
    require(any((root / name).is_dir() for name in ("plans", "sessions")), root, "no plans/ or sessions/")
    plans, sessions, runs, events = {}, set(), set(), []
    for folder, doc in records(root, "plan"):
        key = doc["id"]
        require(key not in plans and doc["status"] in PLAN_STATES, folder, "duplicate ID or invalid plan status")
        require(not re.match(r"^\d{4}-\d{2}-\d{2}-", folder.name), folder, "use a stable plan slug")
        require(not doc.get("runs") and not (folder / "runs").exists(), folder, "store execution in sessions/")
        require(type(doc["priority"]) is int and doc["priority"] > 0, folder, "priority must be a positive integer")
        require(isinstance(doc.get("blockers", []), list) and isinstance(doc.get("depends_on", []), list),
                folder, "blockers and depends_on must be lists")
        require(doc.get("objective") and doc.get("next_action"), folder, "missing objective or next_action")
        plans[key] = {**doc, "path": str((folder / "plan.md").relative_to(root))}
    for key, plan in plans.items():
        for dependency in plan.get("depends_on", []):
            require(dependency in plans and dependency != key, key, f"invalid dependency {dependency}")

    for folder, doc in records(root, "session"):
        key = doc["id"]
        require(key not in sessions and doc["status"] in SESSION_STATES, folder, "duplicate ID or invalid session status")
        day = date.fromisoformat(str(doc["date"]))
        require(folder.name.startswith(day.isoformat() + "-"), folder, "use the actual session date as folder prefix")
        sessions.add(key)
        require(isinstance(doc.get("runs", []), list) and isinstance(doc.get("activities", []), list),
                folder, "runs and activities must be lists")
        for ref in doc.get("plan_refs", []):
            require(ref["id"] in plans and re.fullmatch(r"[a-f0-9]{40}", ref["revision"]),
                    folder, "reference a plan ID and its full private Git revision")
        require(doc.get("runs") or doc.get("activities"), folder, "no executed work recorded, use plans/ for intent")
        for kind, stamp, path, run, outcome in executions(folder, doc):
            require(kind in KINDS, path, "expected physical or simulation")
            if run:
                require(run not in runs, path, f"duplicate run {run}")
                runs.add(run)
            start, end, display = window(stamp, doc, path)
            events.append((start, end, dict(session=key, kind=kind, started_at=display,
                          run=run, outcome=outcome, record=str(path.relative_to(root)),
                          path=str((folder / "session.md").relative_to(root)))))
    return plans, sessions, events


def lookup(root, query):
    plans, sessions, events = scan(root)
    ready = sorted((p for p in plans.values() if p["status"] == "ready" and not p.get("blockers")
                    and all(plans[key]["status"] == "completed" for key in p.get("depends_on", []))),
                   key=lambda p: (p["priority"], p["id"]))
    if query == "check":
        return dict(plans=len(plans), eligible=len(ready), sessions=len(sessions), indexed_entries=len(events))
    if query == "next-plan":
        if not ready:
            return {"result": None, "reason": "No ready, unblocked plan"}
        return {k: ready[0][k] for k in ("id", "priority", "objective", "next_action", "path")}
    kind = query.removeprefix("last-")
    candidates = [e for e in events if e[2]["kind"] == kind]
    if not candidates:
        return {"result": None, "reason": f"No recorded {kind} work"}
    latest = max(start for start, _, _ in candidates)
    matches = [event for _, end, event in candidates if end >= latest]
    return matches[0] if len(matches) == 1 else {"ambiguous": matches}


def configured_root():
    config = Path(os.getenv("XDG_CONFIG_HOME") or Path.home() / ".config") / "labbook/config.json"
    return Path(read(config)["notebook"]["path"]).expanduser()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("query", choices=("last-physical", "last-simulation", "next-plan", "check"))
    parser.add_argument("--root", type=Path, help="Private notebook root (default: installed labbook config)")
    args = parser.parse_args()
    try:
        result = lookup(args.root or configured_root(), args.query)
    except (ValueError, KeyError, TypeError, AttributeError, OSError, yaml.YAMLError) as error:
        parser.exit(1, f"Notebook lookup failed: {error}\n")
    print(json.dumps(result, indent=2, ensure_ascii=False, default=str))


if __name__ == "__main__":
    main()
