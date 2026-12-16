# Hardware setup across projects

Keep each embodiment’s configuration fields and test definitions under `schemas/embodiments/`. Store the actual serial, software, site configuration, measured home, test observations and original operator reviews in the private notebook under `hardware/<embodiment>/<serial>/`. Projects can cite the same setup path and Git revision or content digest. Paths in the setup record are relative to that record. Preserve previous revisions when a setup changes.

For G1-29, record the following qualifications. Use the original measurement or signed receipt as evidence.

| Check | What to capture | When to repeat |
| --- | --- | --- |
| Home repeatability | All 29 joint names in radians, serial, URDF, sample interval and comparison with the recorded home | After recalibration or a change of reference posture |
| Regular mode | Fresh paired FSM ID and submode on the sport-state topic, including freshness limit | At each acquisition |
| Emergency Damping | Exact executable digest, requested FSM, readback, support and observed response | Requalify after changes to firmware, controller, helper or support |
| Normal handback | Target, measured arms, weight through zero and operator observation after release | Requalify after a change to home, controller, handback or payload |
| Uncommanded waist | Actual control ownership and observed waist response | On change of controller, mode or ownership |
| Publisher loss | Observed behavior after communication loss or process exit, or the specific limitation accepted by a reviewer | When the control path or recovery behavior changes |

Record each operator confirmation with its original wording or flags, reviewer, scope and evidence. Keep approvals for gains, payload, motion limits or a hold tied to the exact configuration that was reviewed. A project can reuse the hardware evidence and check whether its own motion fits that scope. Live pose, mode, support, clearance and control ownership still require a current check. Preserve a failed test or a partial review as such. Date measurements and signatures from the source when available and label reconstructed times.

For the PC2 guided review, the launcher writes the exact signed receipt into the serial’s private review directory after a successful review. A repeat archives the same bytes idempotently. Reference relevant receipt hashes and test evidence from the setup record. The record supports discovery and reproduction; the runner enforces its own gates.

## Reusable replay profile

Store run-independent inputs in the private labbook at
`embodiment/<robot-model>/`. Keep the profile JSON beside a `home_position/` directory.
Put measured home records, setup-specific gate ceilings, and the emergency
procedure there. Use separate profiles when units or approved setups differ.
The G1 replay tool binds the selected profile to the run-specific contract.
