"""Check ranking, evidence boundaries and validation in small private-notebook fixtures."""
import json
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "skills/labbook/scripts"))
from labbook_lookup import configured_root, lookup


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data) if path.suffix == ".yaml" else json.dumps(data))


def plan(root, key, **kwargs):
    folder = root / "plans" / key
    doc = dict(id="PLAN-"+key, priority=10, status="ready", objective="Check telemetry",
               blockers=[], next_action="Observe")
    write(folder / "plan.yaml", {**doc, **kwargs})
    (folder / "plan.md").write_text("Instructions")
    return folder


def session(root, suffix, **kwargs):
    folder = root / "sessions" / ("2026-02-01-"+suffix)
    doc = dict(id="SESSION-"+suffix, date="2026-02-01", timezone="Asia/Shanghai",
               status="active", runs=[])
    write(folder / "session.yaml", {**doc, **kwargs})
    (folder / "session.md").write_text("Evidence")
    return folder


def test_latest_per_environment_uses_absolute_time_and_includes_faults(tmp_path):
    f = session(tmp_path, "mixed", runs=["RUN-a", "RUN-b", "RUN-c"])
    for key, kind, hour, outcome in [
            ("a", "physical", "08:30:00+08:00", "failure"),
            ("b", "simulation", "01:00:00Z", "success"),
            ("c", "physical", "08:01:00+08:00", "success")]:
        write(f / "runs" / f"RUN-{key}.yaml",
              dict(id="RUN-"+key, session="SESSION-mixed", environment={"type": kind},
                   start_time="2026-02-01T"+hour, outcome=outcome))
    session(tmp_path, "zzz", activities=[dict(kind="physical", record="session.md",
            started_at="2026-02-01T00:21:00Z", summary="Earlier check")])
    plan(tmp_path, "upcoming")
    last = lookup(tmp_path, "last-physical")
    assert (last["session"], last["run"], last["outcome"]) == ("SESSION-mixed", "RUN-a", "failure")
    assert lookup(tmp_path, "last-simulation")["run"] == "RUN-b"


def test_read_only_and_archive(tmp_path):
    session(tmp_path, "preflight", activities=[dict(kind="physical", record="session.md",
            started_at="2026-02-01T10:00:00+08:00", summary="Passive check")])
    write(tmp_path / "sessions/archive/archive.yaml", dict(purpose="Shared raw data"))
    assert lookup(tmp_path, "last-physical")["run"] is None
    assert lookup(tmp_path, "last-simulation")["result"] is None
    assert lookup(tmp_path, "check")["sessions"] == 1


def test_history_preserves_uncertain_order(tmp_path):
    session(tmp_path, "a", activities=[dict(kind="physical", record="session.md",
            date_only=True, summary="Earlier archive")])
    session(tmp_path, "b", activities=[dict(kind="physical", record="session.md",
            started_at="2026-02-01T03:00:00+08:00", summary="Timed record")])
    assert len(lookup(tmp_path, "last-physical")["ambiguous"]) == 2


def test_ready_priority_dependencies_and_no_eligible_plan(tmp_path):
    for state in ("draft", "blocked", "completed", "in_progress", "superseded"):
        plan(tmp_path, state, status=state, priority=1)
    plan(tmp_path, "waiting", depends_on=["PLAN-draft"], priority=1)
    plan(tmp_path, "missing", blockers=["missing evidence"], priority=1)
    assert lookup(tmp_path, "next-plan")["result"] is None
    plan(tmp_path, "z", priority=2)
    plan(tmp_path, "b", priority=2, depends_on=["PLAN-completed"])
    plan(tmp_path, "a", priority=3)
    assert lookup(tmp_path, "next-plan")["id"] == "PLAN-b"
    assert lookup(tmp_path, "last-physical")["result"] is None


@pytest.mark.parametrize("status", ["planned", "active"])
def test_empty_or_planned_session_is_not_a_result(tmp_path, status):
    session(tmp_path, "proposal", status=status)
    with pytest.raises(ValueError):
        lookup(tmp_path, "check")


def test_check_linked_plan_and_legacy_run(tmp_path):
    plan(tmp_path, "one")
    f = session(tmp_path, "mixed", runs=["RUN-1"], legacy_run_kinds={"physical": ["RUN-1"]},
                plan_refs=[{"id": "PLAN-one", "revision": "a"*40}])
    write(f / "RUN-1.json", dict(id="RUN-1", start_time_pc2_filename="2026-02-01T11:03:45+08:00"))
    assert lookup(tmp_path, "last-physical")["started_at"].endswith("11:03:45+08:00")
    plan(tmp_path, "one", runs=["RUN-1"])
    with pytest.raises(ValueError, match="store execution"):
        lookup(tmp_path, "check")


def test_bad_reference_and_unregistered_run_are_reported(tmp_path):
    folder = session(tmp_path, "a", runs=["RUN-1"], plan_refs=[dict(id="PLAN-unknown", revision="main")])
    with pytest.raises(ValueError, match="plan ID"):
        lookup(tmp_path, "check")
    session(tmp_path, "a", runs=["RUN-1"])
    write(folder / "runs/RUN-2.json", {})
    with pytest.raises(ValueError, match="register run"):
        lookup(tmp_path, "check")


def test_custom_config(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    write(tmp_path / "labbook/config.json", {"notebook": {"path": str(tmp_path / "private")}})
    assert configured_root() == tmp_path / "private"
