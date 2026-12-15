# Physical Unitree G1-29 arm replay

The tool prepares one recorded joint trajectory for the reviewed G1-29
Arm SDK. The saved joint targets drive the arms directly. The SDK owns
bounded joint control and release. Review the plan and rehearse the
operator workflow with actuation disabled before authorizing motion.

## Prepare offline

Use the exact reviewed URDF. The combined labbook CSV provides
`source_time_s`, `command:` and `published_observed:` columns. The physical
planner uses only `published_observed:` joint positions on the
`source_time_s` clock. These are the original simulation's measured arm
positions sampled before the corresponding row's command. It never promotes
the human-controller-derived `command:` stream into a physical replay plan.
Timestamps use seconds and positions use radians.

Simulation servos can overshoot a URDF joint bound slightly. Preparation
projects observed targets onto the exact reviewed URDF limits and records the
affected joints, sample/value counts, and maximum correction in plan
provenance. This transformation is never silent. Execution recomputes
velocity and acceleration from the projected path before connecting.

```sh
python3 scripts/replay_unitree_g1.py prepare \
  --trace left-forward.csv --label left-forward --urdf g1_29.urdf \
  --output left-forward-plan.json
```

The planner checks the URDF limits and prints the plan's SHA-256. Version 2
plans record the selected position stream, clock, and observation order.
Execution rejects legacy or command-derived plans without this provenance.
Review the motion and starting pose in MuJoCo. The same capture evidence
can support a separate hardware plan with a smaller motion envelope.

Pass the same `--home-position FILE` to template, check, rehearse and execute to
use a named stance. The runner checks robot identity, URDF hash, all 29 named
positions and the contract’s home digest. The 14 arm entries determine the
handback target. Rehearsals with a named home start the arm simulation at
that pose. Omitting the option selects the historical zero-home scope.

## Hardware phases and voice

Use the clean SDK checkout at `87e29c262105ed724c41a98b9c619346d3f985e5`.
Choose `--stage hold` for a three-second hold of the live acquisition pose,
`--stage static` for the first trace pose, or `--stage replay` for the trajectory.
Static and replay contracts specify `motion_limits.transition_velocity_rad_s`,
`transition_acceleration_rad_s2` and `trace_displacement_rad`. Their SDK session displacement
covers the widest reviewed joint range. Narrower phase bounds are installed under the publisher
lock for the approach, trace and return. Hold-only contracts keep their acquisition-relative guard.
Generate an unsigned draft with `template` using the same plan, URDF, label,
SDK, stage and stretch as the later run. Review each stage separately.
`rehearse` accepts a draft and runs the operator workflow using the SDK’s MuJoCo
transport and simulated stop. `check` validates the hardware contract, including
the Damping executable hash, offline. Confirm live feedback and control ownership on PC2.

Use Unitree Regular mode for the arm-weight handoff. Locked Standing is a separate state, and Unitree excludes Running mode from this procedure. [Unitree motion guide](https://github.com/unitreerobotics/xr_teleoperate/wiki/Motion)

For physical execution, the runner reads `fsm_id` and `fsm_mode` together from
`rt/sportmodestate`. Acquisition requires stationary Regular mode, `501/0`,
with a sample received in the past 250 ms. If the mode differs, the runner
announces the observed pair and waits for the operator to change it with the
controller. Once the required mode appears, check clearance and press Enter.
The runner checks the mode again immediately before acquisition. Press C to
cancel while waiting. Offline rehearsal supplies a simulated `501/0` pair.
[MoissanClub pre-acquisition check](https://github.com/MoissanClub/demos/blob/efdd5de264e515b9c15dfe58ce577bdcb82f6c82/handshake/continuous_arm.py#L185-L204)

To validate this gate on PC2, run the read-only check with the robot already
supported and an operator at the controller. Use the network interface from
the hardware contract.

```sh
python3 skills/labbook/scripts/replay_unitree_g1.py check-mode --network-interface enP8p1s0
```

When starting outside stationary Regular mode, verify that the prompt reports the
observed pair and waits. After the operator selects Regular mode and the robot
stands still, a fresh `501/0` sample prints PASS and ends the check. If the robot
already reports `501/0`, this tests only the acceptance path. The command opens
only the sport-state subscriber. Arm acquisition and handback require a separate run.

The operator starts the tool in an interactive terminal on the robot host.
It uses a speech program with an English voice (`say`, `espeak-ng`,
`espeak`, or `spd-say`). Verify the English announcements are audible
at the operator's location during the actuation-disabled rehearsal.

1. **Pre-replay** waits for Enter before full-weight acquisition, records the measured starting
   pose, ramps from that pose to the first trace target, and waits for **Enter** after settling.
   Acquisition may start anywhere within the reviewed arm joint limits. For each joint the
   SDK enforces the interval between its live angle and its first target, with the reviewed
   tracking margin on both sides, clipped to the joint limits. Long approaches take longer.
   Each ramp targets the draft’s `motion_limits.target_duration_s` of elapsed time (30 s on PC2).
   A longer distance can stretch the cubic profile to respect speed and acceleration limits.
   Operator pauses and time spent waiting for feedback do not advance the profile. The target
   stays put when the next point would exceed the tracking tolerance. Two seconds of continuous
   inability to advance triggers a fault. Settling, operator inspection and handback add time.
   The JSONL records the scheduled duration and elapsed time to the final target.
   The same policy applies when returning to standing home. Review clearance for the actual path.
2. **Replay** announces the start and runs at one-fifth the recorded
   source-time speed by default (`--stretch 5`). `--stretch 1` preserves
   the recorded source-time duration and is the highest permitted speed;
   the trace excursion cap applies per joint relative to frame one, including during the inspection holds. The tool
   holds the final target after settling and waits for **Enter**.
3. **Handback** for static and replay ramps from the measured arm pose to the reviewed home
   using the same velocity and acceleration bounds as pre-replay. This also applies to C during
   the approach or trace. The hold-only stage commands home directly. At home the runner waits up to five
   seconds for every measured angle to satisfy `abs(q - home) < 0.05`. The arm publisher then
   writes 101 arm weights from 1 to 0 at nominal 20 ms intervals while the
   same SDK publisher continues sending guarded joint commands. The final
   zero-weight write is logged before closing. S and Ctrl-C remain active.
   A failed return or write after acquisition takes the existing fault and
   Damping path. Review both arms’ travel to the selected home even for a hold-only run.
   The runner checks the home envelope against live feedback before acquisition.
   A successful host write leaves actual stock takeover for the operator to verify.
   [Unitree G1-29 source](https://github.com/unitreerobotics/xr_teleoperate/blob/7e5026e4732cf166bcd1210d7958a75575d5fc95/teleop/robot_control/robot_arm.py)

| Keyboard | Voice announces | Action |
| --- | --- | --- |
| `Enter` | Proceed from the announced checkpoint | Start replay or start the post-replay return after the operator has checked the held pose. |
| `P` | Pause or resume | Freeze the phase clock and hold the last requested target. The arm may continue settling toward that target. Press `P` again to resume from the frozen phase time. |
| `S` or `Ctrl-C` | Emergency stop requesting Damping | End the sequence, stop and release the arm writer, and invoke the reviewed Damping command. Verify the resulting robot mode independently. |
| `C` | Complete and release to stock | Before acquisition, close the session. After acquisition, end replay early and run the same reviewed handback. |

The hardware contract must cover the exact plan and URDF hashes and the
robot, firmware, operating mode, stop procedure, control ownership,
support, and motion envelope. The existing Arm SDK validator checks
that contract. Use the offline `review` subcommand with the stage draft, Damping executable and a fresh output path for the signed setup. It checks the plan and scope, presents the setup to the operator, and validates the completed review with the SDK. On the left-outward PC2 launcher, `bash pc2.sh review hold` saves and reuses the matching approval. Repeat reviews cover changes to the approved scope. Physical conditions and live readiness still require verification at each run.

```sh
python3 scripts/replay_unitree_g1.py execute \
  --stage replay --plan left-forward-plan.json --label left-forward --urdf g1_29.urdf \
  --contract reviewed-hardware-contract.json \
  --sdk-checkout /path/to/lerobot \
  --damping-command /path/to/reviewed-enter-damping \
  --output left-forward-hardware.jsonl --enable-motion
```

## Post-replay evidence

Arm samples include pelvis IMU roll and pitch in radians at the recorded robot tick. On a live-gravity tilt fault the SDK context includes both angles from the triggering sample and the configured absolute limit.

The JSONL opens before connection and records plan, contract and damping
command hashes, the `published_observed` position stream, `source_time_s`
clock, observation order, stretch, named joint order, phase transitions, and
the commanded and measured joint position and velocity streams. Each sample
includes the host monotonic send and observation-read times. Motion
samples in the replay phase also carry `trace_time_s` on the original
unstretched trace timeline. Pause and settling samples retain phase
labels. Host observation-read time is the time the application obtained
feedback. Preserve robot-side timestamps separately when available.

For post-run comparison, preserve the JSONL and align replay samples by
`trace_time_s` with the original or time-matched MuJoCo trace. Inspect the
pre- and post-replay endpoints separately. Record return, stock release,
or Damping readback as its own observation.

- [Pinned Arm SDK and contract validator](https://github.com/MoissanClub/lerobot/tree/87e29c262105ed724c41a98b9c619346d3f985e5)

### Measured ramp timing

For a timed segment the movement duration can leave time for settling within an operator-selected arrival goal. Use the acquisition-to-checkpoint or transition-to-home measurements to evaluate arrival. The SDK timing revision accepts an explicitly bounded elapsed integration step and skips missed publisher slots. Run logs include successful write counts, timestamps, measured joints and IMU tilt. Physical tracking and balance guards can extend or stop a ramp.

A replay setup can specify `trace_tracking_margin_rad` in addition to the total excursion from frame one. During playback, each joint is limited to its own recorded range plus that margin, clipped to both the URDF range and the overall excursion. Approach and first-pose settling use the same margin. Record the plan hash, playback stretch, numeric bounds and clock when moving from a static test to a dynamic segment.

### Full-body telemetry

Every sampled phase writes the 29 body motor positions (`body_measured_rad`), velocities (`body_measured_velocity_rad_s`) and estimated torques (`body_estimated_torque_nm`) in the SDK motor-slot order named by `body_joint_order` in the header. The arrays, pelvis IMU quaternion (w, x, y, z), robot tick and monotonic feedback receipt time refer to the same low-state snapshot. Samples are taken at the replay logger's cadence. Existing arm targets and arm measurement arrays use the separate 14-element `joint_order`. Command authority remains confined to the arms. SDK guard faults with diagnostic context also include the joint vectors and orientation at the triggering tick.

Use the URDF digest in the log header when replaying measured joint positions. A full-body pose replay can show leg and waist movement and pelvis orientation. Global root translation, ground contacts and finger positions are outside this measurement set. Historical arm-only replay logs retain their original coverage.

## Run one trace by file path

The operator entry points accept a combined CSV (`source_time_s` and 14 named
`published_observed:` columns) or an exported single-segment trajectory plan.
On PC2 use the installed scripts, or invoke these files from the toolkit scripts
directory. Quote the trace path if it contains spaces.

```sh
bash replay-simulation.sh "/path/to/trace.csv"
bash replay-physical.sh "/path/to/trace.csv" --check
bash replay-physical.sh "/path/to/trace.csv" --enable-motion
```

The simulation command runs the full approach, playback, return and release in
MuJoCo. The physical command defaults to an offline check. The first physical invocation with `--enable-motion` presents the review if needed. To review separately, run `bash replay-physical.sh "/path/to/trace.csv" --review` at the PC2
terminal after its rehearsal. Physical execution keeps the live mode check and
operator checkpoints. Both commands replay only the supplied trace.

The PC2 configuration defaults to the sibling private notebook's
`embodiment/g1_29dof/pc2-replay.json`. Use `--config FILE` to select another
installed setup. Paths in that file resolve from its declared workspace.
Known CSVs and plans select their existing setup by SHA-256. A new CSV gets an
unsigned plan under the configured template's ceilings. Its duration multiplier
can increase to satisfy the command speed and acceleration limits. An explicit
plan JSON carries its own recorded joint projection. Results include the log,
plan, configuration hashes and compressed archive in the configured notebook.

For a measured hardware or simulation capture, the same simulation entry point
accepts a JSONL or compressed JSONL. It reconstructs the saved poses with the
configured MuJoCo renderer. Append `--viewer` to display them. Physical replay
accepts trajectory plans and published-observation CSVs.

Both entry points accept several paths in the supplied order, or `--all` for every registered source in configuration order. Both launchers use verified physical completions to resolve `--remaining`. Batch mode verifies every requested rehearsal before starting any physical motion. Both batch motion and offline batch review (`--all --review` or `--remaining --review`) present one setup questionnaire per group of matching hardware settings. Each listed gesture shows its own stretch, command speed, acceleration, excursion and operator notes. Each approval binds that plan to its exact draft. An existing receipt for that setup is reused on later runs. For two or more ordered trace inputs the runner acquires arm authority once. Once a gesture settles at its endpoint, the runner announces and starts a bounded ramp from the measured pose directly to the next trace’s first frame. At that settled pose, Enter starts the next gesture. The last gesture returns to standing home and releases to stock. C while active returns home early, and S follows the emergency Damping path. One trace retains its single-acquisition and return workflow.

Rehearse the same ordered inputs in MuJoCo before hardware. The sequence receipt binds the order, source plans, per-gesture limits, home and runner versions. Use the same compatible hardware setup across the selection. Each active segment uses its own reviewed rates and bounds. Trace names, file counts and common starting poses are not prerequisites. The sequence archive contains the inputs and one continuous 29-joint JSONL recording with per-sample segment labels and indices, including every inter-trace ramp. A controlled early exit credits settled, completed members only after normal release. A fault retains its evidence and stops the series.

```sh
bash replay-simulation.sh --all
bash replay-physical.sh --all --enable-motion
bash replay-simulation.sh --remaining
bash replay-physical.sh --remaining --enable-motion
```

### Inspect locomotion feedback in the replay log

Each joint `sample` includes a separate `fsm` snapshot from `rt/sportmodestate`.
The two topics arrive independently. A recent joint sample does not establish
the age of the mode reading. One mode update can appear in many samples.

| Field within `fsm` | Meaning |
|---|---|
| `pair` | Last raw `[fsm_id, fsm_mode]` pair, retained even after expiry |
| `status` | `fresh`, `stale`, `missing` before first receipt, or `synthetic` in simulation |
| `received_host_s` | PC2 subscriber callback time in seconds relative to the replay clock origin. Can be negative for an earlier receipt. |
| `received_unix_ns` | PC2 wall-clock time at receipt, in Unix nanoseconds |
| `read_host_s` | Time the replay sampled this mode, on the same monotonic timeline as `host_elapsed_s` |
| `age_s`, `max_age_s` | Elapsed monotonic time since receipt and the 0.250 s freshness limit |

Receipt times are local to PC2. The message has no robot acquisition timestamp.
Missing and synthetic readings have null receipt times and age.

Each `locomotion_mode_decision` logs the snapshot used for the check, phase,
effective `observed` value, `required` pair and `passed` result. Missing or stale
feedback yields a null `observed` value. In an ordered replay, inspect the
`before_playback` decision immediately after Enter. A `fault` includes
`last_mode_decision` so a subsequent update cannot replace that evidence.
For faults unrelated to mode, this is the most recent check and may predate
the fault. Inspect `detail` and the decision time before attributing a cause.

For ordered replay, a rejected approach or playback check adds the failed
`phase` and a `reason` to the fault. The terminal and `detail` identify the
gesture, required pair, and available reading with its age. The codes
`fsm_id_mismatch` and `fsm_submode_mismatch` describe an unexpected pair.
`fsm_stale` preserves the expired pair for diagnosis. `fsm_missing` means
no reading was available. These codes explain the runner's decision. A
submode alone cannot establish whether a foot moved.

### Review planned joint rates

Preview the proposed timing from the terminal. For each gesture the preview shows both signed peaks, the existing absolute limits, the excess, the arm joint, and the playback and source times. Velocity uses the interval midpoint. Acceleration uses the sample boundary and includes starts and stops. The motion description uses joint angle changes and, when the model provides the palm chain, its motion relative to the torso. These are planned quantities.

```sh
bash replay-physical.sh --all --stretch 8 --check
bash replay-physical.sh --all --stretch 8 --review-rates ./rate-review
bash replay-simulation.sh --config ./rate-review/replay.json --all
```

The second command shows the peaks before requesting confirmation for each gesture that exceeds a limit. Enter declines. An accepted selection saves a separate configuration with the exact plan, stretch, previous limits, operator decision and unsigned setup. Choose a new directory inside the notebook session to preserve the decision. For a single gesture replace `--all` with its trace path. Hardware replay uses the resulting configuration after the matching rehearsal and setup review. The ordinary physical runner enforces its live guards.

### Onboard voice prompts

During physical file-path replay, the G1 speaks English using its onboard audio
service. It names the gesture, announces the approach and playback start, says
when it is holding for Enter, and announces pause, resume, the return home and
handoff. Stop and fault prompts report the Damping request. The same operator
instructions remain visible in the terminal. A worker sends the audio requests
so a slow speaker cannot delay the arm loop. A newer phase supersedes speech
still waiting to be sent.

To check the speaker from PC2 without starting replay, run
`bash replay-physical.sh --test-voice` and listen for “This is the robot speaker.
English replay voice test.” The terminal reports whether the G1 accepted the
request. This command uses the configured robot network interface and volume.
