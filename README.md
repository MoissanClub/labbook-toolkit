# Labbook Toolkit

## 1. High-level idea

A robotics labbook helps researchers learn more from each hour of physical robot access. Develop hypotheses, rehearse in simulation, and plan measurements before the lab. During a hardware session, record what ran and what happened with minimal interruption. Afterward, use that evidence to reconstruct the test, examine changes made by people and agents, and decide which findings to publish.

The notebook is a durable research index. A project contains experiments, a session can serve several experiments, and a run captures one execution. A run connects the exact code and configuration to its observations and evidence. Review turns those observations into findings and decisions, with uncertainty and unsuccessful runs preserved.

### Storage design

| Location | Contents |
| --- | --- |
| Public toolkit repository | Shared skills, workflows, schema templates, and installer |
| Private GitHub notebook | Project ideas, experiment plans, session summaries, run metadata, measurements, findings, and evidence manifests |
| Restricted Google Drive folder | Original video, photos, telemetry, datasets, and large artifacts |
| Public project presence | Reviewed results, demos, reproduction instructions, and approved code or evidence |

The private notebook can point to an exact commit in a public code repository. A run's evidence manifest can record an artifact ID, SHA-256, and Drive file reference. The artifact ID identifies the evidence, the hash verifies the bytes, and the provider reference locates them. Public results can point to intentionally published copies of supporting evidence.

## 2. Implemented functionality

- The **labbook skill** covers development, pre-lab planning, in-lab capture, retrospective reconstruction, post-lab analysis, and publication. The toolkit includes YAML templates for experiments, plans, sessions, and runs.
- The **installation skill and interactive script** set up Codex or Claude Code and collect the existing private GitHub notebook, an optional public results repo, and the restricted Drive folder ID or URL. A local Drive for desktop path is optional.
- The installer checks the GitHub repositories' visibility and saves settings outside the checkout. GitHub sign-in uses GitHub CLI and your Git authentication. Drive access uses your browser or Drive for desktop. Uploads and evidence retrieval use your existing Drive tools.

### Install

Clone this repository at the revision you want to install. With Python 3, Git, and an authenticated GitHub CLI on your machine, run:

```sh
python3 skills/labbook-install/scripts/install.py
```

Create the private repository and restricted Drive folder in their respective services if needed. Sign in to Drive and use `gh auth login` if GitHub CLI asks you to authenticate. Use the same HTTPS or SSH approach you use for Git.

The installer copies the skills and stores local settings in `${XDG_CONFIG_HOME:-~/.config}/labbook/config.json`. For an existing legacy installation, use the upgrade command below before running initial setup. Restart the agent to discover the installed skills.

### Check, upgrade, or roll back

Run maintenance between lab sessions from a toolkit checkout or from the
installed `labbook-install` skill. On a Mac with the default Codex skill
location:

```sh
python3 ~/.codex/skills/labbook-install/scripts/install.py check
python3 ~/.codex/skills/labbook-install/scripts/install.py upgrade
python3 ~/.codex/skills/labbook-install/scripts/install.py rollback
```

For a legacy installation, run the same commands with
`python3 skills/labbook-install/scripts/install.py` from a toolkit checkout.
Upgrade discovers existing Codex and Claude Code installations, shows the
available revision and any detected local edits, and asks before replacing
the skills. Use `--agent codex` or `--agent claude` to select one. Upgrade
installs both skills from the same commit. The default is the latest stable
`vMAJOR.MINOR.PATCH` tag, or `main` if no stable tag exists. Use `--ref`
with a tag, branch, or full commit SHA to choose a specific revision.

Previous skills are saved in `labbook-backups` under each agent's config
directory. Rollback restores the most recent snapshot for each selected
agent and saves the replaced files. Keep a toolkit checkout available if
rolling back to a legacy setup that predates the installer. Notebook and
Drive settings are preserved. Restart the agent after either operation.

For the first pilot, verify from a fresh session that one run's manifest leads to the original video and telemetry and that both cover the event you intend to analyze.

### Mandatory measurement

Every experiment must leave evidence for reproduction and iteration, including failed attempts. The [measurement principle](skills/labbook/workflows/measurement.md) defines what the recorder and each experiment own.

### Read-only G1 measurement

The [passive recorder](skills/labbook/scripts/README.md#passive-g1-telemetry)
captures all body motors, two IMUs, raw FSM, observed Arm SDK and LowCmd packets, and candidate
odometry streams with independent receipt timing. It has no motion interface.

### Simulation replay in MuJoCo

From the toolkit checkout, use a Python environment with MuJoCo and a scene
configured for joint position replay. The command below uses source timestamps
to schedule targets on the simulator clock. It saves the joint comparison
report and replay CSV beside the trace.

```sh
python3 skills/labbook/scripts/replay_joint_positions.py \
  --model /path/to/g1-position-scene.xml \
  --trace /path/to/trajectories.json --segment left-forward \
  --review
```

The input can also be a named-joint command CSV with a `time_s` column.
Pass `--reference observed.csv` for an aligned measured trace. Add
`--viewer` for playback on screen. On macOS use `mjpython` in place of
`python3` with the viewer. For historical reproduction, preserve the
original simulator backend and stepping schedule. [Simulation replay workflow](skills/labbook/workflows/joint-replay.md)

### Physical replay on a Unitree G1-29

Prepare one arm trajectory offline using the matching URDF. This example
uses the combined trace CSV that includes commands and published observations.

```sh
python3 skills/labbook/scripts/replay_unitree_g1.py prepare \
  --trace /path/to/left-forward.csv --label left-forward \
  --urdf /path/to/g1_29.urdf --output left-forward-plan.json
```

On the robot host, use the reviewed Arm SDK checkout, an approved hardware
contract tied to the exact plan and URDF, and a reviewed Damping command.
Rehearse the operator controls and audible English prompts with actuation
disabled before authorizing hardware motion. Start the [mandatory paired recorder](skills/labbook/scripts/README.md#mandatory-paired-recording) first. Set `LABBOOK_MEASUREMENT` to its live directory in the controller terminal. A recorder alone cannot authorize motion.

```sh
python3 skills/labbook/scripts/replay_unitree_g1.py execute \
  --stage replay --plan left-forward-plan.json --label left-forward \
  --urdf /path/to/g1_29.urdf --contract /path/to/reviewed-hardware-contract.json \
  --sdk-checkout /path/to/lerobot \
  --damping-command /path/to/reviewed-enter-damping \
  --output left-forward-hardware.jsonl --enable-motion
```

Hardware replay defaults to one-fifth speed. `--stretch 1` selects recorded
speed within the reviewed limits. The tool announces each phase in English.
Press **Enter** at each hold to proceed, **P** to pause or resume, **S** or
**Ctrl-C** to request Damping, or **C** to end early and request stock
control. The output JSONL records requested and measured arm positions for
post-replay comparison. [Physical replay workflow](skills/labbook/workflows/unitree-g1-replay.md)

### Find the latest execution or next plan

Ask the skill for **the last physical session**, **the last simulation session**
or **the next plan**. It looks up actual execution times by environment and
selects ready plans by priority. See [notebook layout and navigation](skills/labbook/workflows/notebook.md)
for the private `plans/` and `sessions/` structure, PyYAML dependency and validation commands.

## 3. Future plan

### Improve measurements project by project

The goal is to increase the chance that a fresh attempt can reproduce a result, and to explain when the evidence leaves reproduction inconclusive. Each project should improve its capture protocol based on the gaps that actually blocked earlier attempts.

1. **Define the claim and the measurement.** Before a run, specify what should recur, under which conditions, with what instrument or signal, and what counts as agreement.
2. **Capture what happened.** Link the run to the protocol version, code, configuration, and evidence. Record timing, calibration, deviations, and coverage where they affect the claim.
3. **Review a reproduction attempt.** Have a fresh reviewer independently reconstruct the setup and recompute the result from the saved evidence. Use a separately authorized new run when the claim requires showing that the behavior recurs. Record agreement, disagreement, or inconclusive evidence.
4. **Change the capture protocol and test it.** If a gap blocks the comparison, propose the smallest measurement change that could resolve it. For example, record a shared synchronization event if camera and telemetry timelines cannot be aligned. Test the new protocol on a subsequent comparable run and record whether it resolved the gap and what it cost in lab time.

Evaluate reproducibility **per claim**, revise capture **per project**, and promote practices to the **shared toolkit** when they help across projects. Preserve prior evidence and criteria so each improvement can be evaluated against the earlier attempt. Use the pilot to decide whether structured measurement specifications and reproduction reviews belong in the shared schemas.

### Extend evidence storage when needed

Google Drive is the initial evidence store. A future S3 integration can provide automated upload and versioned object references if volume or retention needs warrant it. A byte-for-byte migration should preserve artifact IDs and checksums while changing the storage references.

Licensed under MIT.

## Embodiment profiles

Store per-robot measured homes, emergency procedures, and replay ceilings in the private labbook. [Profile layout and G1 usage](embodiment/README.md)
