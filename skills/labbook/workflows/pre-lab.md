# Pre-Lab

Apply the [measurement principle](measurement.md). Define mandatory channels, a recorder readiness check, pre/post windows, loss procedure, simulation inputs and a testable comparison for every attempt.

Create or update the [plan](notebook.md#record-a-plan) in `plans/`. Keep proposed work out of dated execution folders. Split independently gated tests into separate plans.

Goal: maximize information gained during scarce physical robot access.

Before building the test plan, refresh the configured private notebook when its checkout is clean and discover pending ideas and experiments. Prioritize items that match the available robot and are actually ready for physical validation. Separate implementation-pending from validation-ready work. Present a concise shortlist for operator selection; never start robot motion solely because a backlog item exists.

For each planned test record:
- question/hypothesis;
- why physical hardware is required;
- exact code/config candidate;
- observable success/failure criteria;
- evidence/instrumentation required;
- expected safety constraints;
- fallback or isolation test.

Prioritize tests by information value, dependency order, and physical necessity.

Prepare a **minimum useful experiment** so the session still produces knowledge if the main objective fails.

Before lab time, verify logging/video/telemetry, dependencies, configuration, rollback path, and known-safe baseline where applicable. Flag unreviewed high-risk control changes.

Prepare [reproducibility capture](reproducibility-capture.md) before testing.
Record the reference trace and comparison criteria, identify the corresponding
scene and physical setup, and verify that commands and observations can be
aligned on recorded clocks.
