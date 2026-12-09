# Physical Unitree G1-29 arm replay

The tool prepares one recorded joint trajectory for the reviewed G1-29
Arm SDK. The saved joint targets drive the arms directly. The SDK owns
bounded joint control and release. Review the plan and rehearse the
operator workflow with actuation disabled before authorizing motion.

## Prepare offline

Use the exact reviewed URDF. The combined labbook CSV provides
`source_time_s`, `command:` and `published_observed:` columns. For a plain
command CSV with `time_s`, also pass `--reference observed.csv` for the
measured starting pose. Timestamps use seconds and positions use radians.

```sh
python3 scripts/replay_unitree_g1.py prepare \
  --trace left-forward.csv --label left-forward --urdf g1_29.urdf \
  --output left-forward-plan.json
```

The planner checks the URDF limits and prints the plan's SHA-256.
Review the motion and starting pose in MuJoCo. The same capture evidence
can support a separate hardware plan with a smaller motion envelope.

## Hardware phases and voice

The operator starts the tool in an interactive terminal on the robot host.
It uses a speech program with an English voice (`say`, `espeak-ng`,
`espeak`, or `spd-say`). Verify the English announcements are audible
at the operator's location during the actuation-disabled rehearsal.

1. **Pre-replay** announces the approach, records the measured starting
   pose, approaches the first target, and waits for **Enter** after settling.
2. **Replay** announces the start and runs at one-fifth the recorded
   speed by default (`--stretch 5`). `--stretch 1` is the highest
   permitted speed, and reviewed joint limits still apply. The tool
   holds the final target after settling and waits for **Enter**.
3. **Post-replay** announces the return and brings the arms back to the
   measured pre-run pose. After settling it announces stock-controller
   release and invokes the Arm SDK release path.

| Keyboard | Voice announces | Action |
| --- | --- | --- |
| `Enter` | Proceed from the announced checkpoint | Start replay or start the post-replay return after the operator has checked the held pose. |
| `P` | Pause or resume | Freeze the phase clock and hold the last requested target. The arm may continue settling toward that target. Press `P` again to resume from the frozen phase time. |
| `S` or `Ctrl-C` | Emergency stop requesting Damping | End the sequence, stop and release the arm writer, and invoke the reviewed Damping command. Verify the resulting robot mode independently. |
| `C` | Complete and release to stock | End the sequence early and request stock control immediately. No further replay or return targets are sent. |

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
  --plan left-forward-plan.json --label left-forward --urdf g1_29.urdf \
  --contract reviewed-hardware-contract.json \
  --sdk-checkout /path/to/lerobot \
  --damping-command /path/to/reviewed-enter-damping \
  --output left-forward-hardware.jsonl --enable-motion
```

## Post-replay evidence

The JSONL opens before connection and records plan, contract and damping
command hashes, stretch, named joint order, phase transitions, and the
commanded and measured joint position and velocity streams. Each sample
includes the host monotonic send and observation-read times. Motion
samples in the replay phase also carry `trace_time_s` on the original
unstretched trace timeline. Pause and settling samples retain phase
labels. Host observation-read time is the time the application obtained
feedback. Preserve robot-side timestamps separately when available.

For post-run comparison, preserve the JSONL and align replay samples by
`trace_time_s` with the original or time-matched MuJoCo trace. Inspect the
pre- and post-replay endpoints separately. Record return, stock release,
or Damping readback as its own observation.

- [Reviewed Arm SDK and contract validator](https://github.com/MoissanClub/lerobot/tree/39e02d7d2f2bc06353683a612ccca5b82733ea40)
