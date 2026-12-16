# Joint replay in MuJoCo

Use the [motion trace bundle](motion-traces.md) for the durable source, command, and observation datasets.

Use this tool to compare a time series of joint positions with a MuJoCo
simulation driven by the same series. In the default physics mode, the
recorded positions go straight to joint position actuators. Replay uses
no XR input, retargeting, IK, or robot control stack. The previous
sample's target is held while MuJoCo integrates to the next timestamp.
At that timestamp the tool compares the simulated position with the
incoming reference sample and updates the target for the next interval.

This tool's physics mode advances by the source timestamp intervals.
For a prior simulation that advanced by a fixed number of steps per
input sample, reproduce that schedule in the original backend using
the saved joint commands. Compare the original-schedule result and
source-time result independently. Use the source-time result for a
hardware comparison on that schedule.

## Match the G1 replay inputs

For G1 simulation-to-hardware comparisons, prefer the G1 script's
`rehearse` and `execute` commands. They use the same trajectory planner,
arm SDK checks, phase and handback logic, 29-joint measurement fields,
and requested target calculation, with simulation and hardware transports.
The physics model and live feedback still affect the joint response.
[Physical replay workflow](unitree-g1-replay.md)

The standalone MuJoCo runner shares trace decoding and target
interpolation. Pass the same prepared trajectory-plan JSON, segment and
`--stretch` to both tools. Use `--control-period` to sample the shared
linear target function on a nominal publisher grid. Omitting the period
preserves the original source-frame sample-and-hold preview. The standalone
runner uses its scene's dynamics and position actuators. It does not
reproduce the G1 SDK servo or live publisher timing.

`--review` saves a `*.body.jsonl` beside the trace. Use `--body-output`
to capture full-model state on an ordinary run. The log includes every
model joint's position and velocity, including joints outside the replay
target set, with the MuJoCo state layout and actual simulation time.
During replay it also records the requested reference target and the
previously applied target at the observation. Keep the commanded and
measured joint sets distinct in the run record.

## Approach and return

By default, physics replay saves the model's pre-run joint positions,
ramps all joints named in the trace to the first target, and waits for
position and velocity to settle. After replay, it ramps those joints back
to the saved pose. Use `--initial-keyframe NAME` to start from a
particular scene state. Untraced joints are left to the scene's existing
actuators and physics. The return restores joint positions through
actuation, while other simulation state is allowed to evolve.

The default transition target rate limit is 0.25 rad/s for hinges or
0.25 m/s for slides. Use `--transition-speed` to choose a rate for the
model and task. This bounds the rate of the smooth target ramp. The
simulated joint speed still depends on the model and actuator response.
The default position and velocity settling tolerances are 0.02 joint
units and 0.02 joint units per second, with up to five physics seconds
to settle after each ramp. Override these with
`--transition-tolerance`, `--transition-velocity-tolerance`, and
`--settle-timeout`. An unsettled approach skips the trace and attempts
the return. An unsettled approach or return exits nonzero. These phases
run only in MuJoCo.

The replay metrics use only the original trace window. The JSON report
records transition targets, measured endpoints, settling status, and
duration. Use `--no-transitions` when a historical comparison requires
starting directly at the first recorded pose, or use the original native
backend if timing or other starting state must also match.

Use a scene whose support and actuator settings match the physical test.
Physics mode defaults to Earth gravity along MuJoCo's negative Z axis
(0, 0, −9.81 m/s²). Use `--model-gravity` for the scene's own settings
or `--gravity X Y Z` to choose a vector in the model's world coordinates.
A free-standing scene without balance control may fall.

## Inputs

- A MuJoCo MJCF XML file with its referenced assets. Each traced joint
  needs a directly coupled position actuator in physics mode.
- A CSV with `time_s` in seconds and one header per joint. Hinge values
  are radians and slide values are metres. Optional `segment` and
  `sequence` columns identify the recording and sample.
- Alternatively, an exported labbook JSON trajectory plan. The tool
  reads `segments.<label>[].time_s` and `action`. These are previously
  computed commands. To replay a measured trajectory, supply that
  measured joint data in the CSV format.
- Optionally, a JSON joint-name map such as
  `{"shoulder.q": "shoulder_joint"}`. Exact model names are tried first.
  The G1 convention `kLeftShoulderPitch.q` also resolves to
  `left_shoulder_pitch_joint`.

For scenes with bounded, unit-gear torque motors such as the G1 motor MJCF,
`--motor-gains KP KV` configures native MuJoCo position servos for the traced
joints while preserving motor force limits. Choose gains for the simulation
and record them with the model revision. Matching real joint positions also
depends on the robot's low-level gains and physical support.

## Run and evaluate

Install the official `mujoco` Python package. From the labbook skill
directory, for a scene with position servos:

```sh
python3 scripts/replay_joint_positions.py \
  --model /path/to/g1-position-scene.xml \
  --trace /path/to/g1-29-commanded-joint-positions.csv \
  --segment left-forward \
  --output left-forward-replay.csv \
  --report left-forward-match.json
```

The CSV includes source timestamps, elapsed time, targets, and simulated
positions. The JSON reports maximum absolute error and RMSE per joint in
joint units. Supply `--max-error` with your calibration tolerance to
require every joint at every sample to meet it. A failed or incomplete
comparison exits nonzero. The tolerance uses the units of each traced
joint, so choose a homogeneous set when applying one common tolerance.

For a post-run reproduction check, pass an aligned measured trace with
`--reference observed.csv`. Give it the same joint names, observation phase, and sample
timestamps as the command trace. Column order may differ. Select a
different named segment with `--reference-segment` if needed. The tool
rejects missing frames and mismatched timestamps instead of silently
shifting or interpolating. Preserve the alignment method and original
traces in the review record if you prepare a derived reference CSV.

With a reference, the primary report compares simulated and originally
observed positions. It also includes a separate command-tracking report.
Both include per-joint RMSE, peak absolute error, signed error at the peak,
and the peak timestamp, plus first and last samples in joint order. `--max-error` applies to the primary comparison.
The output CSV includes the comparison reference alongside the command
and the simulated position.

For the labbook's post-run review, add `--review`. By default it writes
a `*-reproducibility.md` report and matching CSV and JSON files next to
the input trace. Later attempts get numbered filenames. If replay fails
during setup or execution, the Markdown report records the blocker and
a capture lesson. Use `--learning "…"` to add an experiment-specific
lesson. Link the report in the run's evidence registry.

Add `--viewer` for timed playback. Run the viewer command with `mjpython`
on macOS. `--speed` adjusts viewer pacing. Headless mode runs without
waiting on wall time. Use `--mode pose` for visual inspection with direct
pose placement, which does not test tracking.
