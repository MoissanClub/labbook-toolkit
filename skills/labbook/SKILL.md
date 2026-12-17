---
name: labbook
description: Record and maintain durable robotics development, simulation, pre-lab, physical-run, post-lab, and publication evidence in the robotics labbook. Use for robotics work in directories whose path contains a component starting with `lerobot`, and whenever the user asks to log robotics activities or update the labbook. Use for "the last physical session", "the last simulation session", "the next plan", and equivalent notebook queries.
---

# Robotics Lab Book Skill

## Mission

Use the lab book as the durable research index and knowledge layer for robotics work. Optimize for learning per unit of scarce physical-robot time while preserving enough provenance to reconstruct and critically analyze results later.

The default reading path must remain concise. Preserve forensic detail without forcing a researcher to read it during ordinary review.

## Resolve the private notebook

Read the local installation config at `~/.config/labbook/config.json` (or
`$XDG_CONFIG_HOME/labbook/config.json` when set). Use its `notebook.path` for
research records, its `public_repo` for published results, and its
`evidence` settings for private originals. If setup is missing, use the
`labbook-install` skill. Verify the notebook's origin matches
`notebook.repo` and check its working tree before editing records.
When the checkout is clean and GitHub is reachable, refresh it with
`git pull --ff-only` and record the notebook revision for provenance.
Use the installed toolkit's workflows and schemas. Keep uncommitted work
intact and report when the notebook could not be refreshed.

When the operator has authorized synchronization, stage the intended
records, commit, push to the configured private notebook, and verify the
push. Publication of research results uses the separate publish workflow.

## Notebook layout and direct lookups

Follow [notebook layout and navigation](workflows/notebook.md) for every plan, session, run and lookup. Resolve the private notebook first. For a direct lookup, use [labbook_lookup.py](scripts/labbook_lookup.py) with `last-physical`, `last-simulation` or `next-plan` respectively. Use Python 3.10+ with PyYAML. If the default Python lacks it, check existing robotics environments such as the lerobot Conda environment before installing anything. Read and cite the returned record. Answer directly without launching a session, asking for a backlog selection or commanding equipment.

- Put future work in `plans/<stable-slug>/plan.md` and [plan.yaml](schemas/plan.yaml). Keep one-off tools and tests with the plan. Use readiness, unmet dependencies and priority for selection.
- Create `sessions/YYYY-MM-DD-<slug>/` only for work that actually began. Record the plan IDs and private Git revisions, the actual environment and the offset-aware start time for each execution. Include failed attempts and read-only measurements. Preserve mixed sessions and query each environment separately.
- Use `python3 scripts/labbook_lookup.py check` from the skill directory before committing notebook changes. Validate new links and resolve layout errors. Preserve incomplete evidence and flag unresolved legacy gaps.

## Pending work discovery and handoff

At the start of a development, pre-lab, or physical-lab session, after refreshing the skill:

- Scan `plans/`, `ideas/`, `experiments/`, and project status files for unresolved work, including unimplemented ideas, unfinished simulations, and pending physical validation. Do not rely on a manually curated backlog alone.
- Read the status and next action of candidates relevant to the current robot, repository, and available hardware. Distinguish `proposed`, `in_development`, `ready_for_lab`, `validation_pending`, `blocked`, `deferred`, and `completed` as conceptual states; do not assume all existing records already use this schema.
- Show a short, prioritized list with ID, objective, current readiness, prerequisites, and recommended next action. Rank by expected information value, readiness, dependencies, and available robot access—not only age.
- Ask the operator to select work when multiple candidates exist. Discovery does **not** authorize implementation, physical testing, or robot motion.
- When creating/updating an actionable idea or experiment, record the next agent action, target code repository/robot, prerequisites, readiness, and physical validation status. Prefer adding fields to the existing record over inventing parallel backlog files.
- Update status only from actual evidence: passing tests alone does not make hardware validation complete. If a plan is ready for coding but not physical testing, say so.
- Keep discovery lightweight during active robot operation; do not interrupt an ongoing physical test to enumerate the backlog.

## Durable motion traces

Use the [motion trace bundle](workflows/motion-traces.md) for run evidence.
Record source input, commands issued, and observed state as three independent
time series. Capture every available joint in observed state and keep its
joint order separate from the command order.

**Measurement is mandatory for every experiment.** Follow the
[measurement principle](workflows/measurement.md) before starting. Design
each attempt for offline reproduction, diagnosis and another iteration.
Block control without live measurement. Keep incomplete and failed attempts.
Use independent measurement for every physical experiment. For G1 use the
[read-only DDS recorder](scripts/README.md#passive-g1-telemetry) in its own
process. Review subscriber effects first. A matching recorder can satisfy
a publisher's DDS match check. Require independent robot receiver evidence
for a controlled experiment and document any unavailable coverage.
Keep the controller's exact source input, write log, decisions, RPC results,
operator events and faults. Archive the model, scene, configuration, clocks
and initial state. Run [offline review](scripts/g1_telemetry_review.py)
before claiming replay coverage. Record missing streams and assets.
Retain every observed partition with the manifest. Distinguish measured packet rates
from robot publication rates and classify silent or placeholder signals explicitly.
A coverage result never authorizes arm acquisition or replay.

## Determine the mode first

Classify current work as one or more of:
- **development** — ideation, implementation, simulation, debugging away from physical hardware;
- **pre-lab** — preparing a physical test session;
- **in-lab** — actively using physical robot hardware;
- **retrospective capture** — reconstructing a session that already happened from agent history, Git, files, artifacts, and operator recollection;
- **post-lab** — deeply reviewing a completed physical session;
- **share/publish** — producing downstream communication or reusable engineering output.

Read the corresponding file in `workflows/`. Retrospective capture follows `retrospective-capture.md` and is distinct from post-lab analysis.

## Capture simulation and hardware reproduction inputs

For an experimental simulation or physical run, follow
[reproducibility capture](workflows/reproducibility-capture.md) and use the
[run template](schemas/run.yaml). Record the exact scene, effective
settings, initial state, and input/output traces for simulation. For a
physical run, capture the actual setup, commands, and measurements and
link its simulation counterpart when available. Preserve evidence hashes
and capture gaps before interpreting results. For replay, preserve both the
source and simulation clocks, actual physics steps per command, and whether
each observation was taken before or after the command. Report initial and
final measured positions per trace segment. Verify reproduction on the
original stepping schedule and use a separately identified source-time
replay when comparing to hardware.

## Record a shared home position

Store each measured posture once in the private notebook under
`home-positions/<embodiment>/<id>.json`. Use the [home-position schema](schemas/home-position.schema.json).
Record every body joint by model name in radians, robot identity, model and feedback hashes,
capture time, and how the angles were estimated. Save a new record for a new pose. For G1-29, run
`scripts/record_g1_home.py` with Python using `--feedback`, its matching `--contract`,
and a new `--output` path. It computes medians from a successful physical read-only capture.
Both replay tools accept `--home-position FILE`. The G1 runner selects its 14 arm
joints by name and binds the record hash to the handback scope. MuJoCo physics replay
with transitions uses the trace joints’ home entries as its starting and return pose.
A recorded home position is distinct from an individual run’s measured start state.

## Replay recorded joint poses in MuJoCo

Use [the joint replay tool](scripts/replay_joint_positions.py) for a
calibration review that sends timestamped joint targets directly to
MuJoCo position actuators and evaluates simulated positions at the trace timestamps. It accepts a named-joint CSV or an exported trajectory-plan
JSON. Use the original trace when available and preserve its provenance.
See [joint replay usage](workflows/joint-replay.md) for input fields,
name mapping, and the distinction between pose playback and tracking tests.

## Prepare a physical Unitree G1-29 arm replay

Use [the physical arm replay tool](scripts/replay_unitree_g1.py) to turn
a named-joint trace into a reviewable offline plan. Follow the
[hardware workflow](workflows/unitree-g1-replay.md) for the matched URDF,
approved contract, simulation rehearsal, and one-segment execution on the
robot host. The operator confirms the phase changes at the terminal. A local plan or passing simulation does not authorize motion.

For simulation and hardware comparisons, replay the same named target set
and capture all available joints, including joints outside that target set.
Record the command schedule, observed state, and effective commands so
differences in model behavior and timing can be evaluated separately.

Use [G1 measurement](scripts/g1_measurement.py) for LowState feedback in
SDK replay, simulation rehearsal and read-only diagnostics. Keep sensor decoding
there so monitors, traces and diagnostics share one sample. Check the
[measurement fields and clocks](workflows/unitree-g1-replay.md#shared-g1-measurements)
before aligning observations and mode changes.

For G1 replay, inspect the central FSM partition and the monitor's first alert alongside
the first successful arm-weight write, both Enter events and the controller's
decision. A warning marks a measurement. Only the runner requests an action.
Keep the private `.traces` directory with the event log, including failed runs.
Use the [simulation export workflow](workflows/unitree-g1-replay.md#export-physical-measurements-for-mujoco)
to compare issued positions with independent observations.

When designing or revising physical replay tools, use the [physical replay review guidance](workflows/physical-replay-review.md) to scope operator decisions, explain the basis of limits, and verify that the archived setup and whole-body measurements support the intended reproduction.

When a proposed physical replay exceeds a command velocity or acceleration limit, show both actual planned peaks beside the current limits, the excess, the joint, source and playback times, and the local movement in plain language. Use the prepared trajectory and its selected clock. Offer the terminal rate review in the hardware workflow so the operator can accept or decline the exception for that exact plan and stretch. Preserve the decision and matching simulation evidence in the labbook.

## Fundamental rules

### 1. Reference sources of truth; do not duplicate them
Code history belongs in the code repository. Record repository + exact revision/PR, not copied diffs. Large artifacts belong in artifact storage. Agent transcripts belong in their native/archive location. Keep private originals in the configured evidence store. Use artifact IDs, SHA-256 digests, and provider references in evidence.json.

### 2. Physical experimental runs require provenance
For every meaningful physical experimental run, preserve the exact code/configuration state that actually executed, the run boundary/time, relevant evidence references, and short operator observations. If the working tree was dirty, preserve a checkpoint or complete patch/snapshot.

Do not inflate every lab activity into an experimental run. Classify activities when useful as:
- **preflight** — readiness, connectivity, read-only checks, instrumentation validation;
- **run** — execution intended to generate evidence about an experiment/question;
- **diagnostic** — targeted troubleshooting/measurement;
- **cleanup** — shutdown, restoration, artifact preservation.

Only `run` activities normally need full run records. Promote a preflight/diagnostic to a full run record when its evidence materially supports an experiment.

### 3. Capture now; understand later
During physical lab work, minimize human interruption. Prefer automatic capture and short timestamped observations. Deep explanation belongs in post-lab review.

### 4. Separate the human view from the forensic record
A session should normally have layers:

- **session.md** — concise human summary, readable in roughly 1–2 minutes;
- **session.yaml** — structured identity, status, capture provenance/coverage, experiment/run references;
- **timeline.jsonl** (or timeline.md when more practical) — detailed chronology, commands, setup/tool failures, warnings, low-level timestamps worth preserving;
- **runs/** — structured evidence for meaningful experimental runs;
- **evidence.json** — artifact registry, hashes, storage references, known missing evidence;
- **analysis.md** — deep post-lab reasoning, created during post-lab review rather than capture.

Do not put the full forensic chronology or long command listings into `session.md`. Do not duplicate information already present in run records unless needed to understand the session quickly.

### 5. Separate evidence from interpretation
Maintain these distinctions:
- **raw evidence** — logs, video, telemetry, code/config state;
- **observation** — what was directly observed/measured;
- **hypothesis** — a proposed explanation/prediction;
- **proposed finding** — an interpretation the evidence appears to support;
- **reviewed/validated finding** — a conclusion that passed appropriate evidence and human review;
- **decision** — an action/choice based on findings and constraints.

Never silently upgrade an agent hypothesis into a validated finding.

### 6. Preserve uncertainty, contradictions, and corrections
Record competing explanations, unexplained behavior, negative results, and conflicting evidence. Do not optimize the notebook for a clean success narrative.

If later inspection reveals that earlier evidence or interpretation was wrong, preserve the historical record and explicitly document the correction/supersession. Do not silently rewrite history.

### 7. Treat demos appropriately
A successful run demonstrates that behavior occurred under that run's conditions. Do not generalize reliability without supporting repeated/controlled evidence.

### 8. Record capture provenance and coverage
Every physical session should say how the record was captured and what it may be missing. This is especially important for retrospective reconstruction and multi-agent lab days.

Prefer structured fields such as:

    capture:
      method: retrospective        # live|retrospective|mixed
      sources:
        - codex_session
        - git
        - filesystem
        - operator_recollection
        - telemetry
      coverage: partial            # complete|partial|unknown
      known_gaps:
        - activity before this agent session
        - video not captured

Do not claim complete-day coverage merely because one agent session was reconstructed carefully.

### 9. Lab-book automation does not authorize robot motion
Never infer permission to actuate a physical robot from permission to update the notebook. Respect independent safety and execution controls.

## Core relationships

    Project -> Experiment -> Plan -> Session -> Run -> Evidence
    Evidence -> Analysis -> Finding or decision -> Follow-up plan or publication

An experiment may span multiple sessions. A session may contribute to multiple experiments. A session also contains non-run activities such as preflights, diagnostics, and cleanup.

## Agent responsibilities by mode

### Development
Retrieve relevant prior findings/decisions; associate substantial work with a project/experiment; simulate what can be learned without robot time; preserve assumptions requiring physical validation.

### Pre-lab
State what each physical test is intended to learn; prioritize by information value and physical necessity; define success/failure criteria; ensure evidence capture is ready; prepare fallback/isolation tests and a minimum useful experiment; flag unreviewed/high-risk control changes.

### In-lab
Reduce documentation burden; preserve activity/run boundaries, code/config state, evidence, brief observations, and material agent changes; troubleshoot rapidly without presenting guesses as facts; preserve unresolved questions. Keep the human-facing summary lightweight.

### Retrospective capture
Reconstruct what happened from available sources before context is lost. Preserve provenance and uncertainty. Create a concise session summary plus forensic timeline/evidence references. Do not perform a long root-cause analysis unless necessary to correct factual evidence. Explicitly record coverage and known gaps.

### Post-lab
Use the preserved capture as input. Audit material changes; distinguish tested from untested; compare runs/evidence; separate observations from explanations; identify contradictions/missing evidence; propose high-information next tests; seek human review before promoting consequential conclusions. Put substantial reasoning in `analysis.md`, not the capture timeline.

### Share / Publish
Trace claims to reviewed evidence. Lightweight sharing should not overstate generality. Rigorous publication should clean experimental code, add tests/docs, and preserve reproducibility/provenance.

## What belongs in session.md

Optimize `session.md` for a researcher returning days or months later. It should normally answer:

1. What were we trying to learn/accomplish?
2. What did we physically test?
3. What happened — including important failures or sim-to-real differences?
4. What material code/config changes mattered?
5. What does the evidence support so far?
6. What remains uncertain or unreviewed?
7. What should receive attention in post-lab analysis / the next lab session?

Detailed shell commands, routine dependency/tool setup failures, exhaustive warnings, and low-level timestamps belong in the forensic timeline unless they materially affected the experiment.

## Writing style

Lab records should be concise, factual, and useful months later. Prefer explicit uncertainty over persuasive prose. The existence of detailed evidence is not a reason to make the default human view long.

Durable research records should use **agent-neutral language**. Avoid first-person agent phrasing such as "I found", "my earlier claim", or "I changed". State the evidence, correction, or action directly; keep Codex/Claude/other agent identity in provenance fields or timeline attribution when it matters. The notebook should read naturally regardless of which agent opens it months later.

When both matter, distinguish **software validation** (tests, lint, simulation/static checks) from **physical validation** (robot behavior and measurements) in the human-facing summary. Do not let passing software checks visually blur into evidence from physical hardware.

## Multi-agent behavior

Codex, Claude, and future agents use this same protocol. Do not create agent-specific versions of scientific conclusions. Record agent/session provenance where useful, but organize knowledge around projects/experiments/runs rather than conversations.

A physical lab session may span multiple agent sessions. Merge their evidence at the lab-session level while preserving which source supplied each reconstructed fact when material.

## Human authority

Agents may draft observations, hypotheses, analyses, and proposed findings. Consequential or reusable findings retain review status until explicitly reviewed/accepted by the researcher.

## Reuse hardware setup across projects

Use the [embodiment setup workflow](workflows/embodiment-setup.md) and the [G1-29 schema](schemas/embodiments/g1_29.schema.json) for serial-specific calibration, configuration, physical checks and scoped review receipts in the private notebook.
