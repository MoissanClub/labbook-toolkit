# In-Lab

[Measurement is mandatory](measurement.md). Start the recorder first, verify fresh data before control, preserve post-run evidence and flag any interruption. Keep emergency controls independent.

At the first actual attempt, follow [record execution](notebook.md#record-execution). Pin the plan revision. Record a read-only diagnostic as an activity even if no run is created.

Goal: preserve evidence while consuming as little operator attention as possible.

For each meaningful run:
1. mark the run boundary/time;
2. capture exact code/config state actually executed;
3. associate relevant experiment(s);
4. capture references to telemetry/log/video evidence;
5. accept a very short operator observation;
6. record material agent changes made since the previous run.

Prefer timestamped facts over explanations.

When troubleshooting, agents may propose hypotheses and make authorized code changes, but must not record guesses as findings.

Preserve failed runs and negative evidence.

Do not let lab-book automation authorize robot actuation. Physical execution follows the robot project's separate safety controls and human authorization.

For experimental runs, follow [reproducibility capture](reproducibility-capture.md).
Save the effective scene and initial state for simulation, or the actual setup
and measured initial state for hardware. Before closing out, verify that the
command and observed-state streams cover the intended interval.
