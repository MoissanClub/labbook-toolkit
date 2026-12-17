# Post-Lab

Apply the [measurement review](measurement.md#after-every-attempt) even to read-only checks and failures. Document reproduction, first divergence, evidence gaps and the next test.

Review [execution records](notebook.md#record-execution) in place. Update the originating plan and put follow-up protocols under `plans/`. Check the layout before committing.

This is the primary deep-review phase.

Produce a review package containing:

## 1. Timeline
Reconstruct runs, observations, agent sessions, and material changes in chronological order.

## 2. Change audit
Explain material code/config changes. Mark each as tested/untested and reviewed/unreviewed. Highlight control/safety-sensitive changes.

## 3. Run comparison
Compare relevant runs against code/config/evidence. Identify correlations without claiming causality unless the experiment supports it.

### Joint-position replay check

For simulation and physical runs with a joint-position trace, retrieve the
scene, launch settings, and starting state recorded in the
[reproduction bundle](reproducibility-capture.md). Use the
[MuJoCo joint replay tool](joint-replay.md) in physics mode with the
recorded timestamped command trace and matching simulation configuration.
Run replay with `--review` during post-run review. Save the Markdown report
and its CSV/JSON companions in the same folder as the input trace. If the
evidence is archived remotely, put the report alongside the archived trace
and link it from the notebook. Record scene load and physics execution
status, the exact command, and the number and interval of frames replayed.

For reproduction of a prior simulation, first replay the recorded commands
using the original backend, initial state, gravity and actuator settings,
and actual stepping schedule. Use the original native replay path with
saved joint commands when it is needed to reproduce the stepping or
low-level dynamics. For a timed hardware comparison, drive the simulation
at the recorded command timestamps and collect a matching reference.
If the schedules differ, report their outcomes independently. Include
source and simulator durations, physics step or control periods, and
observation phase in each report. When diagnosing host load or timing
jitter, compare the source, host monotonic, and simulation timelines by
sample sequence. Check for late, coalesced, or skipped samples and
changes in physics steps before attributing a joint error to the model. If the original stepping or observation
phase cannot be established, mark original-run reproduction inconclusive.

When the original observed joint positions are available, use them as the
comparison reference. Align clocks and joint names using the run's timing
evidence before comparison. Keep the original traces and document any
resampling, gaps, or alignment uncertainty. Save target, simulated and
reference streams, and report per-joint RMSE, peak absolute and signed
error, and the timestamp of the peak. Judge the result against the
experiment's stated tolerances. For each segment, list the first and last
measured joint positions in a declared joint order, together with their
timestamps or sequence numbers. Identify whose observations are shown
and mark an interrupted endpoint explicitly. Link the unrounded arrays
or raw trace when rounding for the summary.

If only the command trace is available, report command tracking and mark
reproduction of observed motion as unverified. If the scene cannot be
loaded, the run settings cannot be recreated, or comparison coverage is
incomplete, report the blocker and the next piece of evidence needed.
Keep completed replay, successful match, and inconclusive comparison as
separate outcomes. The Markdown report answers whether the trace can
reproduce in simulation, what the joint-level gaps are, and what to
capture differently on the next run. Use `--learning` or add a reviewed
note to record experiment-specific findings. Link the output and report
in the run evidence registry.

## 4. Interpretation
Separate:
- direct observations;
- hypotheses/candidate explanations;
- proposed findings;
- contradictions/missing evidence;
- conclusions supported strongly enough for human review.

## 5. Next tests
Design high-information experiments, especially tests that distinguish competing explanations and tests that can be completed in simulation before using the robot.

## 6. Human review
Do not silently promote consequential proposed findings to validated/reusable knowledge. Preserve corrections and superseded interpretations.

