# Designing a physical replay workflow

## Ask for a decision once

Repeated confirmations about unchanged equipment invite rubber-stamping and make a genuinely new risk harder to notice. Before adding a prompt, identify what decision the operator can make and what has changed since they last made it.

- Keep the robot-specific setup reusable across projects. Bind its review to the robot, firmware, payload, controller ownership, home posture, support and stop procedure. Show the operator which of those assumptions changed.
- For a batch on one setup, show each gesture's path, timing and exceptional limits together. One review can cover the listed gestures while each receipt binds its exact plan and settings. On a repeat or resume, verify the receipt and the recorded completion automatically. A new gesture can require a path or rate decision without reopening unrelated hardware questions.
- Keep live checks and movement checkpoints at the time they matter. Read the current mode and feedback age automatically. Ask for clearance before acquisition or movement where the operator must inspect the actual workspace. State plainly what will happen after Enter.
- Show the decision in the terminal and retain the machine-readable evidence underneath. For a rate exception, show the existing limit, signed peak, units, joint, playback and source time, and what the arm was doing. Show the scope and effect of acceptance. [G1 operator workflow](unitree-g1-replay.md)

## Explain what each limit protects

Record the signal, units, phase, reference frame or posture, enforcement point, value, action on exceedance, and source of the limit. Include the hazard or experimental purpose, evidence supporting the number, and who can change it.

| Basis | How to treat it |
|---|---|
| Physical or manufacturer-rated constraint | Cite the exact model, rating and operating conditions. Keep it enforced independently of an experimental rate approval. |
| Protective live guard | State the failure it detects and the stop or release action. Record whether the threshold comes from a specification, measurement or conservative engineering judgment. A guard can serve a real safety function even when its numerical setting is heuristic. |
| Experimental or legacy setting | Identify its original scope, such as a small-displacement hold, a target slew rate or a settling tolerance. Compare the proposed run with that scope and present a bounded change for review and rehearsal. |
| Unknown provenance | Label the basis unknown and preserve the current enforcement while investigating. Avoid presenting it as a proved injury threshold or assuming it can be waived. |

A target-rate exception applies to the specified command path and timing. Actual joint velocity, torque and balance can respond differently. Record the independent measured guards and the observed motion. Two limits with the same numerical value can protect different phases and answer different questions.

## Prove the archive can answer the experiment

Start from the question a future operator will ask, such as “did the shoulder accelerate because the target changed?” or “did the feet step during handback?” Capture what would distinguish the alternatives.

- **Reproduce the setup.** Save the invocation, actual code revision and dirty changes, effective configurations and hashes, dependency versions, robot identity and firmware, controller modes and ownership, gains and limits. Record payload, floor and foot placement, support or gantry conditions, initial measured posture, and the named home reference. For simulation, preserve the scene and assets, base constraints, actuator and contact models, initial state, physics step and command schedule. Mark unknowns explicitly.
- **Record the whole response.** Save source samples, requested targets, commands actually written after limiting, and measured positions, velocities and available torque estimates. Include every measured joint, especially joints controlled by stock firmware. Keep the joint order, units, frames, pelvis orientation, robot ticks, host monotonic timestamps and source clock. Identify which streams share a sample and which require alignment.
- **Include the boundaries and failures.** Capture acquisition, approach, holds, playback, return, authority transfer and release. At a guard trip, retain the triggering signal, limit, timestamps, adjacent ticks and command history when available. Preserve incomplete attempts. For a claim about stepping, add synchronized foot video, contact data or a time-marked operator observation. Mark an unobserved foot outcome unknown.
- **Replay from the saved files.** Verify hashes, sample coverage, timing, endpoints and release outcome. Load an archived hardware recording in the intended viewer. Report measured-pose playback separately from a physics rehearsal or a validated dynamics match. Record what the model can reproduce and what remains unobserved. [Reproduction workflow](reproducibility-capture.md)
