# Embodiment profiles

Store replay settings by robot model in an `embodiment/` directory in the private
labbook. A model folder can hold multiple profiles and home records when robots
or setups differ.

```text
embodiment/
  g1_29dof/
    profile.json
    home_position/
      measured-standing.json
  so101/                         # Future adapter and profiles
    profile.json
    home_position/
      measured-home.json
```

A version 1 profile identifies the model and physical unit, pins the source model
and measured home by SHA-256, and records the emergency action, mode readback,
and replay gates. The home path is relative to the profile. The G1 adapter also
expects a Damping helper digest and the G1 SDK gates in its Arm SDK joint order.
Measure each robot's home and review its gates and emergency procedure for the
setup. A future SO-101 adapter must define how its own gates and emergency action
are enforced.

Keep measured homes, serials, and reviewed setup values in the private labbook.
The separate hardware contract remains the source of operator approval for a
specific physical replay.
