# Motion trace bundles

Follow the [measurement principle](measurement.md). For paired G1 runs the controller owns source input and issued commands. Its local observation file stays empty. The independent recorder owns observations. Retain both directories, their shared measurement ID and their distinct clock origins.

Use the three motion datasets as the durable run record. Store the bundle
with the run and link it from the session evidence. The shared Python writer
is `scripts/trace_bundle.py`.

| File | Contents |
| --- | --- |
| `source_input.jsonl` | Original input samples, including a source clock ID and timestamp when available. A replay archives its original joint-position input here. |
| `command_trace.jsonl` | Commands issued at the MuJoCo actuator boundary or handed to the G1 SDK transport, with the commanded joint order in the manifest. |
| `observed_trace.jsonl` | Measured state. MuJoCo preserves full-model `qpos` and `qvel` with joint addresses. G1 preserves the 29 body positions, velocities and estimated torques plus pelvis orientation. |
| `trace_manifest.json` | Schema version, clock, origin, joint layout, backend and capture status. |

`elapsed_s` means seconds since run start on the manifest clock. Use
simulation time for MuJoCo and monotonic elapsed time on hardware. G1
observations currently use host feedback receipt time and preserve the
device tick separately. The SDK rehearsal uses host-monotonic scheduling.

Each stream has its own sequence and sample rate. Preserve archived source
timestamps in their original clock. For archived replay input, run
`elapsed_s` is null because a source frame may be interpolated, skipped, or
reused during the new run. Where a command maps directly to a source frame,
record the source sequence. CSV comparisons and the legacy replay event log
are still available for analysis. A MuJoCo pose preview has observations and
an empty actuator command stream.

The replayers create a bundle by default. Use `--trace-dir` to choose its
path. Use a new directory for each attempt. A manifest marked `closed`
means writing finished, and the replay outcome is recorded separately.

The [passive G1 recorder](../scripts/README.md#passive-g1-telemetry) keeps
body feedback in `observed_trace.jsonl`. Its manifest maps `observed_partitions`
to additional `observed_trace.<topic>.jsonl` files. Each has a separate
sequence starting at zero on the same host-monotonic elapsed clock. Keep
all partitions together and align by elapsed time, never by row number.
LowCmd traffic observed from other publishers belongs to observed data.
Passive source and issued-command files stay empty.

For physical G1 recording keep the original controller bundle as well as
the independent receiver. `observed_trace.arm_sdk.jsonl` and
`observed_trace.lowcmd.jsonl` preserve received commands with separate clocks
from the local send events. Never relabel received traffic as locally issued.
The [capture review](../scripts/g1_telemetry_review.py) checks integrity,
compares ordered payloads and exports position-only inputs. Keep all raw
packets for replay of authority, gains, velocities and torques. Attach source
input, control decisions, RPC outcomes, model/scene assets and unmeasured
setup conditions to the session. Report unobserved channels and missing
clock anchors explicitly before inferring sim-to-real gaps.
