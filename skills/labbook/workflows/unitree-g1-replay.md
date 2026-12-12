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

## Hardware phases and voice

Use the clean SDK checkout at `87e29c262105ed724c41a98b9c619346d3f985e5`.
Choose `--stage hold` for a three-second hold of the live acquisition pose,
`--stage static` for the first trace pose, or `--stage replay` for the trajectory.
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
   pose, approaches the first target, and waits for **Enter** after settling.
2. **Replay** announces the start and runs at one-fifth the recorded
   source-time speed by default (`--stretch 5`). `--stretch 1` preserves
   the recorded source-time duration and is the highest permitted speed;
   reviewed joint limits still apply. The tool
   holds the final target after settling and waits for **Enter**.
3. **Handback** commands zero radians for all 14 arm joints and waits up to five
   seconds for every measured angle to satisfy `abs(q) < 0.05`. The arm publisher then
   writes 101 arm weights from 1 to 0 at nominal 20 ms intervals while the
   same SDK publisher continues sending guarded joint commands. The final
   zero-weight write is logged before closing. S and Ctrl-C remain active.
   A failed return or write after acquisition takes the existing fault and
   Damping path. Review both arms’ travel to zero even for a hold-only run.
   The runner checks the home envelope against live feedback before acquisition.
   A successful host write leaves actual stock takeover for the operator to verify.
   [Unitree G1-29 source](https://github.com/unitreerobotics/xr_teleoperate/blob/7e5026e4732cf166bcd1210d7958a75575d5fc95/teleop/robot_control/robot_arm.py)

| Keyboard | Voice announces | Action |
| --- | --- | --- |
| `Enter` | Proceed from the announced checkpoint | Start replay or start the post-replay return after the operator has checked the held pose. |
| `P` | Pause or resume | Freeze the phase clock and hold the last requested target. The arm may continue settling toward that target. Press `P` again to resume from the frozen phase time. |
| `S` or `Ctrl-C` | Emergency stop requesting Damping | End the sequence, stop and release the arm writer, and invoke the reviewed Damping command. Verify the resulting robot mode independently. |
| `C` | Complete and release to stock | Before acquisition, close the session. After acquisition, end replay early and run the same zero-home handback. |

The hardware contract must cover the exact plan and URDF hashes and the
robot, firmware, operating mode, stop procedure, control ownership,
support, and motion envelope. The existing Arm SDK validator checks
that contract. Add the reviewed damping command's SHA‑256 under
`emergency_damping.sha256` and set `emergency_damping.reviewed` to true
only after the robot-host command and the mode handover have been reviewed.
The command must be a standalone executable and return promptly. Exercise
the independent lab stop as part of the approved rehearsal.

```sh
python3 scripts/replay_unitree_g1.py execute \
  --stage replay --plan left-forward-plan.json --label left-forward --urdf g1_29.urdf \
  --contract reviewed-hardware-contract.json \
  --sdk-checkout /path/to/lerobot \
  --damping-command /path/to/reviewed-enter-damping \
  --output left-forward-hardware.jsonl --enable-motion
```

## Post-replay evidence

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
