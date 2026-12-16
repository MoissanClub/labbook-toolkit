# Physical Unitree G1-29 arm replay

Use the [motion trace bundle](motion-traces.md) for the durable source, command, and observation datasets.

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

## Select a reusable embodiment profile

Pass `--embodiment-profile /path/to/embodiment/g1_29dof/profile.json` in place of
`--home-position` when generating a template, reviewing, rehearsing, checking, or
running a replay. Keep the same profile across those steps. Its digest is part of
the contract scope. The template proposes the profile ceilings and pins the
Damping helper digest. It starts unreviewed.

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

### Shared G1 measurements

Use [G1Measurement](../scripts/g1_measurement.py) once per LowState stream.
The timed SDK controller, monitor and trace writer share an immutable sample.
The older SDK still receives its original message for compatibility. Its
controller logs can lack a sample ID. Use the tick and receipt time for those
logs and preserve any ambiguity.

- Each received packet gets a run-local `observation_id`. Join alerts to
  `observed_trace.jsonl` with that ID. The same robot tick can repeat across
  packets. The host receipt time is independent of controller polling.
- Record all 29 body positions, velocities and estimated torques, pelvis
  orientation (wxyz and roll, pitch, yaw), tick and mode bytes. The optional
  `gyroscope` and `accelerometer` fields preserve SDK vectors when supplied.
  Missing keys mean unavailable. Check coverage before making IMU claims.
- The observed FSM snapshot carries the separate sport-state receipt time
  and age. An alert can contain a newer FSM pair than the attached body's
  observation. Preserve both. Gate decisions take a fresh snapshot.
- SDK simulation also stores simulation time, qpos and qvel. The fixed-base
  rehearsal can have placeholder motor slots. Use simulator state to assess
  joint motion and retain the recorded scope limitations.

For a passive diagnostic, initialize the sport reader, start the recorder,
then use `subscribe_lowstate` with a `G1Measurement` instance. Close the
subscriber before draining the recorder. The measurement path has no
publisher. Keep the same three streams, leaving absent input and command
streams empty. The controller alone applies replay gates and stop actions.

### Distinguish a warning from a replay decision

Both physical runners start the read-only monitor automatically. Its background
thread prints changes in the FSM pair, freshness and requested arm weight.
The controller logs changes and announces warnings at its next update, including
during the approach, first-pose hold, pause, playback and return. No keyboard
input is needed to see a change. The reader keeps transient changes between
controller updates. `monitor_overflow` means that some events were lost.

- The first Enter requests acquisition. The controller checks for fresh
  `501/0` before activation. Both Enter events use `operator_continue` with
  distinct phases, `acquisition` and `ready_to_replay`.
- `arm_weight_written` records a successful local write at weight zero or one.
  `locomotion_mode_change` records when the host observed a new pair or
  freshness status. When available these records include the latest 29-joint
  and pelvis snapshot with its independent receipt time.
- `locomotion_mode_alert` records a warning or recovery. An alert by itself
  sends no commands. A change to `501/1` does not prove that the robot stepped
  or that the authority request caused the change.
- Ordered replay still requires fresh `501/0` before each approach and again
  on the playback Enter. A failed active gate ends the sequence and requests
  Damping. While blocked, the prompt explains this consequence. C requests
  normal return and S requests emergency Damping. A single trace retains its
  acquisition gate and reports changes after activation as warnings.
- Use `fsm.received_host_s` for the receipt and `host_elapsed_s` for log time.
  The decision snapshot records what the controller actually evaluated.
  The SDK watchdog and joint guards remain active independently.

### Export physical measurements for MuJoCo

Keep the private event log and matching `*.traces/` folder together. The file
launcher copies the folder into the archive beside the compressed log. Keep
the raw measurements in private evidence storage. Store a reference and
checksum in the labbook for large bundles.

The writer records original plan frames per segment, successful SDK writes
(including the disabled handshake, hold and handoff), and every delivered
LowState callback from connection to shutdown. SDK arm commands include
targets, velocity, gains, feedforward torque and weight. Feedback includes all
29 body joint positions, velocities, estimated torques, pelvis IMU, tick and
the latest independently timed FSM. Inspect `trace_manifest.json` for clocks,
joint orders, sample counts, maximum host gaps, file checksums, and known gaps.
Drops before the subscriber cannot always be detected. A failed run retains
an incomplete bundle. Recording faults invalidate the export.

SDK rehearsals save `scene.mjb`, the pre-step integration state in `scene.json`,
and simulation time, qpos and qvel at feedback. The SDK adapter populates only
the arm feedback slots in rehearsal. Use the recorded MuJoCo state to inspect
other model coordinates. The hardware launcher references its rehearsal when
available. A legacy rehearsal may lack a scene. Preserve the URDF, associated
assets, support geometry, payload and firmware information separately when
needed. World translation, foot contacts and the stock controller's internal
state are unavailable through this recorder.

For an offline position comparison, select a zero-based segment and specify
the largest feedback interpolation interval acceptable for the experiment.
Here 20 ms is an example. Run from the toolkit scripts directory.

```sh
python3 export_g1_replay.py /private/run.traces /private/aligned --segment-index 0 --max-gap-s 0.020
python3 replay_joint_positions.py --model /private/matched-scene.xml --trace /private/aligned/commands.csv --reference /private/aligned/observed.csv --no-transitions --review
```

The exporter uses full-weight playback packets, includes pauses within that
interval, and interpolates measured arm positions at host send times. It rejects
extrapolation, excessive feedback gaps and checksum failures. `alignment.json`
preserves the last full measurement at or before the first command. The
position-only example initializes at the first target and uses the supplied
scene's actuators. It does not restore the measured base state, emulate
firmware, apply packet gains or feedforward, or compensate transport delay.
Use the original packet and feedback streams for those investigations.

When deploying updated code, refresh the reviewed runner fingerprints in the
host configuration and repeat the matching rehearsal. The launcher checks
configured hashes and includes measurement, monitor and recorder code in rehearsal identity.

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
