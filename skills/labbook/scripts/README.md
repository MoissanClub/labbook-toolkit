# Labbook script architecture

The replay tools answer three questions. What motion did the source request?
What commands did the runner issue? What did the robot or simulator do?
The tools preserve each answer independently so a reviewer can locate where a
trajectory diverged.

For session history, plan selection and structure checks, use
[labbook_lookup.py](labbook_lookup.py). See [notebook navigation](../workflows/notebook.md)
for the queries and record formats.

## Choose an entry point

| Task | Start here | Result |
| --- | --- | --- |
| Test position tracking in a MuJoCo scene | [replay_joint_positions.py](replay_joint_positions.py) | Replay of named joint targets, measured positions and a comparison report |
| Rehearse a G1 plan with the Arm SDK workflow | [replay-simulation.sh](replay-simulation.sh) | Simulated session with the G1 runner, checkpoints and capture |
| Inspect a measured G1 pose log | [replay-simulation.sh](replay-simulation.sh) with a JSONL or compressed JSONL log | The configured renderer displays measured poses. This path cannot evaluate physics tracking. |
| Run the reviewed G1 hardware workflow | [replay-physical.sh](replay-physical.sh) | Physical runner with setup checks, operator checkpoints and telemetry |
| Compare issued hardware targets with measurements in MuJoCo | [export_g1_replay.py](export_g1_replay.py) | Aligned position CSVs for the direct MuJoCo runner |

Read the [G1 operator workflow](../workflows/unitree-g1-replay.md) before
hardware use. The [direct MuJoCo workflow](../workflows/joint-replay.md)
explains the simulation timing and comparison options.

## How a replay runs

```mermaid
flowchart TD
    A["G1 simulation or physical launcher"] --> B["g1_trace_replay.py"]
    B --> C["replay_unitree_g1.py · single plan"]
    B --> D["g1_replay_sequence.py · ordered plans"]
    C --> E["g1_replay_session.py · session and transport"]
    D --> E
    E --> F["Arm SDK simulation or physical robot"]
    G["replay_core.py · trace loading and scheduling"] --> C
    G --> H["replay_joint_positions.py · direct MuJoCo"]
    F --> I["G1 measurement and recording"]
    I --> J["trace_bundle.py"]
    H --> J
```

Both shell launchers select Python and call [g1_trace_replay.py](g1_trace_replay.py).
It resolves input by content, checks the configured code fingerprints and setup,
selects a runner, and archives the result. The single-plan runner
[replay_unitree_g1.py](replay_unitree_g1.py) prepares and validates a plan.
[g1_replay_sequence.py](g1_replay_sequence.py) coordinates an ordered batch
under one arm acquisition. Each plan keeps its own limits and segment index.

[g1_replay_session.py](g1_replay_session.py) provides shared transport,
operator input, phase handling and control decisions. The approach moves to
the first pose, playback follows the plan, and the return phase moves to the
configured home before handback. [replay_core.py](replay_core.py) provides
common trace parsing and trajectory scheduling. The direct MuJoCo runner
uses those utilities and steps its own scene without the G1 SDK session.

## Follow one G1 measurement

Follow the [measurement principle](../workflows/measurement.md) for every experiment.

```mermaid
flowchart LR
    DDS["Body, FSM, IMUs, commands and odometry"] --> M["Independent g1_telemetry"]
    M --> O["Observed trace and topic partitions"]
    M --> G["Readiness status"]
    G -->|startup and pre-acquisition| C["Controller"]
    DDS -->|own live body and FSM feedback| C
    C --> E["Decisions, alerts, faults and cleanup"]
    C --> W["Source input and issued commands"]
```

| Responsibility | Owner | What to inspect |
| --- | --- | --- |
| Acquire feedback | [g1_measurement.py](g1_measurement.py) | Robot tick, receipt time, 29 joint positions, velocities and estimated torques, pelvis orientation and optional IMU vectors |
| Subscribe to locomotion state | [g1_replay_mode.py](g1_replay_mode.py) | DDS subscription and the `fsm_id`, `fsm_mode` pair |
| Monitor changes | [g1_replay_monitor.py](g1_replay_monitor.py) | `SportModeReader` tracks transitions, missing or stale feedback and arm-weight writes. Its display thread can report changes while control is waiting. |
| Record evidence | [g1_replay_capture.py](g1_replay_capture.py) | `ReplayCapture` queues issued packets and, in rehearsal, observations. A separate writer thread serializes them. |
| Decide and act | [g1_replay_session.py](g1_replay_session.py) and [g1_replay_sequence.py](g1_replay_sequence.py) | `ModeLog` records warnings and decisions. The runner evaluates gates and handles operator commands. |

Physical capture and control run in separate processes. A slow terminal or disk should never
determine the freshness of a control decision. Check for `monitor_overflow`,
`capture_error` and an incomplete manifest before drawing conclusions from
missing events or samples.

### Where to add a measurement

[`G1Measurement.receive`](g1_measurement.py) creates one immutable
`Observation` per LowState packet. The monitor, writer and timed SDK use that
sample. The legacy SDK retains its raw callback type. For a new sensor, copy
its values while the packet is valid and expose the fields on the observation.
Test both present and missing data. For example, the recorder preserves the
gyroscope and accelerometer vectors when the IMU supplies them. An absent
vector cannot establish zero motion.

Use the [passive recorder](#passive-g1-telemetry) for diagnostics. Each observation ID belongs to one subscription. Align across processes by monotonic origin on a common boot and check ticks. Several packets can share a tick.

**Example.** Suppose the last body packet arrived at 1.000 s with FSM
`501/0`. A sport packet reports `501/1` at 1.010 s. The monitor can attach
the earlier body sample to the new event. The saved observation still carries
the FSM known at 1.000 s. If the operator presses Enter at 2.000 s, the
controller checks the latest available reading and its age then. The event,
body observation and gate decision answer different questions. This ordering
alone cannot establish what caused the transition.

## Read the three durable traces

[trace_bundle.py](trace_bundle.py) creates a manifest and three JSONL streams.
Start with `trace_manifest.json` for the backend, clock, joint order, sample
counts and completion status. Each stream has its own sequence numbers.

| File | Meaning | Common interpretation error |
| --- | --- | --- |
| `source_input.jsonl` | Original input to this run, such as unstretched plan frames | A replay plan may already be derived from an earlier observation. Follow its provenance to find the original human or model input. |
| `command_trace.jsonl` | Issued targets for the selected joints. G1 packets also include gains, target velocities, feedforward torques and arm weight. | A successful SDK write confirms a local request. It cannot prove actuator acceptance. |
| `observed_trace.jsonl` | Feedback from all available joints and associated state | The G1 arm workflow commands 14 joints and records 29 body slots. SDK rehearsal can fill only the arm slots. Inspect simulated `qpos` and `qvel` for model state. |

Direct MuJoCo replay uses elapsed simulation time. G1 SDK bundles use host
monotonic time for write starts and feedback receipts, including during SDK
rehearsal. Use the recorded simulation timestamps for physics analysis when
available. Archived source frames may have a separate `source_time_s` and
no run-relative `elapsed_s`. Align by clock and joint name. Matching row
numbers across files can pair unrelated samples.

For a physical-to-simulation comparison, the exporter verifies the bundle,
selects a continuous playback interval and interpolates measured positions at
command times. It rejects gaps above the selected tolerance and refuses to
extrapolate. The resulting position replay omits the original gains,
feedforward terms and stock locomotion dynamics. Keep the original bundle
alongside the derived comparison.

## Where other changes belong

| Change | Files |
| --- | --- |
| Robot profile and reviewed limits | [embodiment_profile.py](embodiment_profile.py) and the [embodiment workflow](../workflows/embodiment-setup.md) |
| Capture or load a measured home | [record_g1_home.py](record_g1_home.py) and [home_position.py](home_position.py) |
| Preview planned rates and review a setup | [g1_replay_rates.py](g1_replay_rates.py), [g1_replay_review.py](g1_replay_review.py) and [archive_hardware_review.py](archive_hardware_review.py) |
| Onboard announcements | [g1_replay_voice.py](g1_replay_voice.py) |
| Trace schema and clock conventions | [Motion traces](../workflows/motion-traces.md) and [reproducibility capture](../workflows/reproducibility-capture.md) |

Keep reusable scripts here. Store one-off diagnostics, measured homes,
setup receipts and session notes in the private notebook. Store original
media and large capture archives in restricted evidence storage. Record
file IDs and SHA-256 digests in the session's `evidence.json`.

## Passive G1 telemetry

Use [g1_telemetry.py](g1_telemetry.py) on a host with Unitree SDK2 Python
and Cyclone DDS. Pick the verified robot interface and a new private path.

```sh
umask 077
python3 g1_telemetry.py --network-interface "$ROBOT_INTERFACE" --domain-id 0 \
  --seconds 10 --output ./new-passive-bundle
```

The recorder opens subscribers only. It never takes authority. This separate
process adds no extra subscriptions to the replay controller. It uses the
same [measurement module](g1_measurement.py) and [FSM reader](g1_replay_monitor.py)
for body snapshots. Changes to measurement code change replay fingerprints.
Keep existing receipts and rehearse the new revision before any motion review.

| Topic | Observed file suffix | Contents |
| --- | --- | --- |
| `rt/lowstate` | main file | 29 q/dq/tau_est, pelvis IMU and temperature, robot tick, latest FSM, body_motor arrays for ddq, temperature pairs, vol, mode, motorstate, sensor and reserve |
| `rt/secondary_imu` | torso | Quaternion, RPY, gyro, acceleration, temperature |
| `rt/sportmodestate` | fsm | Every received ID, submode, task ID, task time and Unix receipt ns, including repeated values |
| `rt/arm_sdk` | arm_sdk | All 35 wire slots plus 14 named targets, velocities, Kp, Kd, feedforward, mode, CRC and authority weight in slot 29 |
| `rt/lowcmd` | lowcmd | All transmitted slots, modes, targets, gains, tau, reserve and packet CRC as received. Publisher, CRC validity and application unverified |
| `rt/odommodestate`, `rt/lf/odommodestate` | odom, odom_lf | Probe the unitree_go SportModeState binding for position, velocity, yaw speed, device stamp, error code, IMU and opaque foot array |

The body file also stores LowState version, CRC, reserve and wireless remote
bytes when present. Keep these files private. The raw foot array cannot establish G1 contact or force. Preserve raw SDK
units and unknown fields without assuming calibration. Review zero-only
fields and odometry frame, drift and sign independently.

Read `trace_manifest.json` before using the files. The recorder computes
Hz from delivered row intervals, tracks maximum gaps, repeated ticks, FSM
edges, field coverage and nonzero counts. Its bounded writer fails on queue
overflow or invalid JSON numbers. It cannot detect every upstream DDS loss.
A closed manifest describes file completion. Inspect the outcome separately.

- Exit 0, `coverage_passed`, requires body, FSM, torso, LowCmd and at least
  one odometry source. For windows of at least one second require at least
  80% time coverage per continuous stream. Arm SDK traffic is intermittent. Gaps or terminal age over 250 ms
  invalidate the two IMUs or FSM for this diagnostic only.
- Exit 3, `partial`, preserves useful data when extra fields or streams are
  unavailable or inconclusive. Check subscription errors and per-topic status.
  Odometry needs advancing stamps, finite nonzero evidence and no error codes.
- Baseline failure exits 1. Interruptions or recorder errors leave an
  incomplete manifest. Retain the directory and use a new path for a retry.

### Mandatory paired recording

Run the recorder as an independent process in a dedicated terminal. For an
idle inventory, Arm SDK silence is expected. For controlled G1 runs use `--paired`. This requires the Arm SDK subscription and implies `--expect-arm-sdk`.
The recorder subscribes to both command topics in either case. A reader
can satisfy the [SDK publication match check](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/unitree_sdk2py/core/channel.py).
Verify the intended robot receiver independently before pairing with a
controller. Do not infer readiness from a successful write. Keep the
controller's own safety feedback and logging enabled.

```sh
python3 g1_telemetry.py --network-interface "$ROBOT_INTERFACE" --until-enter \
  --paired --output passive.traces --robot-urdf robot.urdf \
  --contract-json contract.json --context-json context.json
```

Use a new local directory on the same Linux host and boot. Each controller claims one recording exclusively. Set the same
`--domain-id` as the controller (default 0). The paired context requires
nonempty strings for `robot_serial`, `setup`, `receiver_evidence` and
`simulation_assets_or_gaps`. Record how the intended robot reader was
verified. These declarations require operator review. They cannot prove
physical identity or safety. A URDF alone cannot reproduce the environment.

Wait for **Measurement ready**. In the separate controller terminal set

```sh
export LABBOOK_MEASUREMENT=/absolute/path/to/passive.traces
```

[Pairing](g1_measurement_gate.py) checks the live writer lock, advancing
ticks, 29 populated slots, body IMU, fresh FSM and matching interface,
domain, boot, configured serial and URDF hash. Receipt evidence must be
at most 250 ms old. Start a new attempt after an interruption. The
controller checks before startup, again before activation, and after
cleanup. There is no recording bypass for hardware replay or the authority
probe. Measurement loss during motion does not initiate a robot action.
Follow the reviewed stop procedure. A failed final check invalidates the
capture. Offline checks and rehearsals work without a live robot.

Keep both directories. The controller bundle has an empty local observed
file. Its measurement ID links it to the passive bundle. Stop with Enter
after controller cleanup and the post-run window.
Enter here ends recording only. Ctrl-C leaves an incomplete capture.
Allow space for all raw streams. The recorder logs counts while waiting.
Use `--seconds` for a standalone bounded capture. Supply the exact model and reviewed
contract when available and use a credential-free context JSON for run ID,
robot, firmware, support, payload, tool revisions and controller settings.
Add `--scene-mjb` and `--scene-json` for the matching simulation scene and
initialization metadata. Hash and retain external assets separately.
Missing assets appear in the manifest. Timing uses host receipt and records
the Linux boot fingerprint for cross-process alignment when available.

### Offline review

```sh
python3 g1_telemetry_review.py passive.traces review --controller controller.traces
```

For paired review, exit 2 signals gaps such as partial coverage or differing command payloads. Review the report before drawing conclusions. For aligned replay use [the export procedure](../workflows/unitree-g1-replay.md#export-physical-measurements-for-mujoco) with `--measurement passive.traces`. Legacy single-bundle exports omit that argument.

Omit `--controller` for a standalone recording. Keep both bundles, controller
events, source inputs and the external timeline. The review checks capture
hashes, exports all 29 measured joints to `observed.csv`, and splits received
arm targets at every change away from full authority. Read `review.json` for
the initial observation at or before the first positive weight, its age,
data limitations and segment boundaries. Check gaps and controller phases
before choosing a segment. These CSVs use the position replay format.
The raw packet streams retain partial weights and non-position fields.

For paired bundles the review compares 14 targets, velocities, feedforward,
gains, modes and arm weight in order at wire precision. It reports the first
divergence and compares time bounds only for equal nonempty sequences with
shared Linux boot and monotonic clock evidence. Earlier controllers without
clock anchors support payload comparison only. A matching sequence cannot
prove delivery upstream, robot acceptance or which controller sent a packet.
