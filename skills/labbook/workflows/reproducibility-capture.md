# Capture a reproducible simulation or physical run

Follow the [measurement principle](measurement.md) for every attempt. Retain the original evidence when iterating.

Use the [motion trace bundle](motion-traces.md) for the durable source, command, and observation datasets.

Use this workflow for executions that support an experiment, a calibration,
or a simulation-to-hardware comparison. Keep the run record short by linking
large or reusable artifacts through the evidence registry. Record the
settings that actually took effect and preserve checksums for exact inputs.
Reuse an existing bundle by reference when its contents match.

## Before execution

Define the claim and the comparison before choosing what to record. Specify
reference signals, joint names and ordering, units and coordinate frames,
time alignment, comparison interval, and acceptance tolerances. Identify
whether the reference is a recorded command, a simulator observation, a
hardware measurement, or an independent observation. If comparing joint
tracking, use the same saved command trace and compare measured simulator and
hardware positions as separate streams.

Prepare the recorder and verify that a short trace contains commands,
observations, and timestamps in a usable format. Record the exact launch
command and working directory, repository revisions and dirty snapshots,
dependency or container lock, simulator and backend versions, and runtime
parameters needed to execute it. Capture relevant seeds and sources of
nondeterminism. Record path and environment overrides with secrets omitted.

## Simulation scene and initial state

Preserve the exact scene loaded by the simulator. For MuJoCo, archive the
root MJCF and its referenced includes, robot description, meshes, assets,
and plugins. For a scene built from URDF or generated in code, preserve
the generated scene or a reloadable model snapshot when available, plus
the builder revision, source assets, inputs, and generation command.
If the full scene cannot be exported, preserve the reproducible build
recipe and a manifest of input hashes. Record any resulting gaps.

Capture effective runtime settings that can differ from the source scene.
Include simulator version, gravity and gravity compensation, time step,
integrator and relevant solver or contact settings, ground and fixtures,
actuator model and gains, and control period. Save the starting state at
the replay boundary, including floating-base pose and velocity, joint
positions and velocities, actuator/controller state, and any relevant
buffers or random state. A simulator reset command alone does not establish
which state was used. Capture a state snapshot when possible.

## Physical setup and counterpart

Record the actual robot variant, firmware, controller mode, command path,
joint mapping and zero/calibration state, gains and limits where observable,
and the measured initial pose. Preserve the setup that affects the comparison,
including support or restraint, contacts and surface, payload, sensor placement
and calibration, and relevant environmental conditions. A setup diagram,
photos, or measurements may be the best way to capture fixture geometry.
Distinguish readbacks and measurements from nominal settings and operator
reports. Mark inaccessible settings as unknown.

Link the corresponding simulation run and its exact scene when one exists.
Otherwise record the simulated counterpart as planned or unknown and link
the physical setup evidence needed to build it later. Record material
differences such as floating versus supported base, floor contact, firmware
or servo behavior, and sensor alignment. Workflows that capture evidence
do not authorize robot motion.

## During execution and closeout

Record the commands actually applied and the positions independently
observed, each with timestamp, clock source, schema, units, and sampling
or control rate. If the streams use different clocks, capture an alignment
event or estimate the offset and uncertainty. Preserve delays, clipping,
dropped samples, holds, and stop boundaries where relevant. Keep source,
processed command, and observed-state streams identifiable.

Measure all available robot joints during simulation and physical replay,
even when commands target only a subset. Record both joint orders, units,
and any unavailable or fixed coordinates. Keep base or pelvis measurements
with the same clock and sequence identifiers. Include the effective applied
target as well as the original trajectory value when the controller
resamples or limits commands.

For each replay sample, link the source sequence and timestamp, the host
monotonic times when processing starts and the command and observation
occur, and the simulator time at observation. Record the applied command
index, the number and size of physics steps between observations, and
whether the observation precedes or follows the command. On hardware,
capture command send or apply time and observation time on identified
clocks. Document the offset or alignment method before comparing times
across clocks.

Record how the runner handles late input or a busy host. Identify whether
it processes every frame, catches up, skips or coalesces samples, or
advances physics from host time. Preserve actual scheduling delays,
missed deadlines, and skipped samples when observed. Host load can
stretch elapsed computer time without changing a fixed-step replay's
simulation trajectory. If frames are dropped or stepping depends on host
time, the applied commands or simulator timing can change as well.

For each segment, retain the starting state snapshot and the first and
last measured joint samples with sequence, timestamp, joint names, units,
and order. Include both moving and held joints. Preserve the first and
last applied targets separately so the reviewer can identify initial
offsets, endpoint drift, and segments that stopped before the planned end.

Record the scene bundle, starting state, setup, command trace, and
observations in the run's evidence manifest with stable artifact IDs,
storage references, and hashes. Check that the files can be read, cover the
intended interval, and can be interpreted with the recorded clocks and units.
Record failures and missing inputs explicitly. For a retrospective record,
mark reconstructed values and their sources.

In [post-lab review](post-lab.md), run the MuJoCo replay tool in physics
mode for joint-position experiments. Preserve execution status, aligned
joint traces and the per-joint comparison report. For an inconclusive
comparison, identify the missing input or measurement and propose the
smallest capture change to test on the next comparable run.
