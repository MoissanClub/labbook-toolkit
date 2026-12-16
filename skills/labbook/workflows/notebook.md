# Notebook layout and navigation

Keep reusable tools in the public toolkit and research records in the configured private notebook. These are the private paths relative to the notebook root.

| Path | Contents |
| --- | --- |
| `ideas/`, `projects/`, `experiments/` | Research questions, project scope, hypotheses, criteria and links |
| `plans/<stable-slug>/` | [plan.yaml](../schemas/plan.yaml), plan.md, one-off tools, tests and input references |
| `sessions/YYYY-MM-DD-<slug>/` | [session.yaml](../schemas/session.yaml), session.md, a timeline, evidence.json and runs/ for executed work |
| `sessions/.../runs/<RUN-ID>.yaml` | [Run record](../schemas/run.yaml) for one execution. JSON is also supported. |
| `embodiment/`, `hardware/` | Robot-specific measurements, setup and review receipts |

Large originals live in restricted evidence storage. Link provider IDs, sizes
and SHA-256 digests from evidence manifests. Keep private scripts and credentials out of this toolkit.

## Answer a lookup

Resolve and refresh the configured notebook as described in [SKILL.md](../SKILL.md).
Use [labbook_lookup.py](../scripts/labbook_lookup.py) from this skill's directory.
Use a Python 3.10+ environment with PyYAML, such as the lab's existing robotics
environment. For a new environment install with `python3 -m pip install PyYAML`.
The script reads the installation config by default. Use `--root PATH` to check
another checkout. It performs no writes or device access.

| Request | Command | Answer |
| --- | --- | --- |
| The last physical session | `python3 scripts/labbook_lookup.py last-physical` | Latest real robot execution, including read-only measurements and interrupted attempts |
| The last simulation session | `python3 scripts/labbook_lookup.py last-simulation` | Latest executed simulation or simulator rehearsal |
| The next plan | `python3 scripts/labbook_lookup.py next-plan` | Ready plan with the lowest positive priority number, then stable ID |
| Check the notebook | `python3 scripts/labbook_lookup.py check` | Validate layout, metadata and references before saving updates |

Read the returned report and evidence. Cite the relevant private paths or GitHub
links and the notebook revision. Report the recorded time with its offset, run
ID when present, outcome and any relevant limitations. For plans give the goal,
next action and prerequisites. A lookup alone never starts a run.

One visit can contain both environments. Rank each kind by actual start time
across sessions, including failed attempts. Directory dates, commit time, file
modification time and the last entry in a list can all mislead. If the output
is ambiguous, preserve the tie unless evidence resolves it. A date-only record
represents its entire local day. Unit tests, synthetic controller mocks, a
proposal, and analysis of past data do not establish a new robot or simulator
execution. If no eligible plan exists, say so and report relevant blockers.
If tooling is unavailable or metadata is incomplete, inspect the source records
directly, disclose the limitation and avoid presenting an uncertain result as verified.

## Record a plan

1. Give each independently schedulable protocol a stable `PLAN-` ID and a
   date-independent folder. Put the question, prerequisites, test steps,
   instrumentation, pass/fail criteria and fallback in `plan.md`. Store
   one-off scripts under `tools/` and their checks under `tests/`.
2. Use `draft` while preparing. Set `ready` when the next step can be taken.
   List unmet conditions in `blockers` and prerequisite IDs in `depends_on`.
   Only ready plans with no blockers and all prerequisites completed qualify.
   Keep motion authorization separate. Scheduling or postponing changes no IDs.
3. Pin the private plan revision before execution. Keep the plan in place,
   even when completed. Mark work `in_progress`, `blocked`, `completed` or
   `superseded` according to evidence. Return a repeatable plan to `ready`
   when another attempt is actually requested. Never move results into a plan.

## Record execution

1. Create or resume the dated session when an attempt begins. Use its actual
   local start date and IANA timezone. Link every executed plan in `plan_refs`
   by ID and full private notebook commit. Record the exact toolkit revision
   separately. Unplanned work may use an empty list. A plan can span visits.
2. Register each run ID in `runs`. Set `session`, `environment.type`
   (`physical` or `simulation`) and offset-aware ISO 8601 `start_time` in its
   record. Capture incomplete and failed trials. For a real preflight without
   a run, add an `activities` item with `kind`, `started_at`, relative evidence
   path `record` and `summary`. Record the first execution before validation.
3. Update the timeline and evidence during capture. Move the session through
   `active`, `capturing`, `review_pending`, `reviewed` and `closed` as appropriate.
   Link follow-up plans. Preserve the history when changing a protocol.
4. Run `check` before committing. Resolve validation errors and verify changed
   links and evidence hashes. Check the referenced plan at its pinned revision.
   Never fabricate missing records to make a check pass.

For migration, keep original run bytes. A session can group older IDs by
environment in `legacy_run_kinds` to read historical JSON with alternate time
fields or a session-day fallback. Historical activities may use `date_only: true`
when more precise timing is unavailable. Legacy supporting directories with
`archive.yaml` and a `purpose` are excluded from execution counts. New raw
assets belong with their actual execution or in the evidence store.
