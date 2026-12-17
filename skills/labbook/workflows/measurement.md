# Measurement is mandatory

Design every experiment so that tomorrow someone can investigate an unexpected result in simulation. This includes read-only diagnostics, stationary holds, rehearsals, aborted starts and faults. Preserve the original attempt before changing anything. A missing signal is a finding to address before repeating the experiment.

## Who records what

| Evidence | Owner | What belongs there |
| --- | --- | --- |
| Source input | Experiment | Original model, human or replay input with its own timestamps and mapping, operator actions, transformations and selected targets |
| Command trace | Experiment at the transport boundary | Successful local writes, actual targets, gains, velocities, torque, mode, authority, write timing and ordering. Log failed attempts separately with their outcome. |
| Observed trace | Central measurement | Every delivered packet at its own cadence, including uncommanded joints, IMUs, motor health, FSM and submode, observed bus commands, odometry and configured external sensors. Preserve clocks, units, mappings, sequence, gaps and invalid fields. |
| Decisions and context | Experiment event log and session | Phase, timing, operator approvals, exact gate inputs and age, alerts, controller state, exceptions, RPCs, release, Damping and cleanup. Save the relevant snapshot for a fault. |
| Reproduction inputs | Session and shared capture tools | Exact code, configuration, model and assets, initialization, timing, environment, calibration, setup, known omissions, checksums and evidence references |

Use the [three trace datasets](motion-traces.md). Events and reports explain those datasets. A standalone observation can have empty source and command streams. Never invent commands from observed motion. Preserve local safety feedback and fresh decision checks independently. Keep continuous sensor history in the central recorder. A DDS delivery, a successful write and an actuator response establish different facts.

## Before and during an attempt

1. Specify the claim, required channels, start and end windows, timing tolerances, initial conditions and replay comparison. Identify the earliest event that could invalidate the claim. Include the baseline before that event.
2. Rehearse recording and playback offline. Verify space, clocks, signal identity, rates and missing data. For hardware, verify the intended receiver independently, review added subscribers and agree on the response to measurement loss. Record actual support, payload, firmware, calibration and controller settings.
3. Start measurement before the experiment. Verify live advancing data before enabling control and again before acquisition. If required measurement is unavailable, remain read-only and document the blocker. Readiness never authorizes motion.
4. Keep recording through operator waits, aborts, faults, stop or handback, cleanup and the planned post-run window. During motion the controller retains the reviewed stop policy. Measurement failure invalidates coverage. Follow the reviewed procedure and block further attempts until resolved. The recorder never drives the robot.
5. In simulation use the common trace writer with the simulation clock, effective scene, integration state and full model state. Preserve host timing separately. On physical G1 use [paired recording](../scripts/README.md#mandatory-paired-recording). Other robots need equivalent coverage. Record unsupported channels explicitly.

## After every attempt

Keep private originals and both manifests, including incomplete captures. Verify hashes, actual interval, measured rates, packet gaps and clock alignment. Distinguish controller completion, recording quality and reproduction. Write the [post-lab review](post-lab.md) beside the trace.

- Can the result or first failure be reproduced? Replay issued commands against the matching scene and starting state. For a read-only test, replay captured inputs through the decoder or decision logic. Document what a mock or position-only replay omits.
- Where does it diverge? Compare intended and issued commands, issued and received packets, then measured and simulated positions for every comparable joint. Report timing, per-joint errors, first divergence, FSM transitions, authority changes and uncertainty. Separate missing evidence from a tracking error.
- What should change? Name the smallest logging, model or controller change that could distinguish competing explanations. Test it against the preserved trace, record the result and link a follow-up plan with a measurable success criterion. If replay is blocked, identify the missing evidence and make collection the next test.
