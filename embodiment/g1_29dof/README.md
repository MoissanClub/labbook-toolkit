# Unitree G1 29-DoF

The profile uses the existing `g1_29` embodiment identifier. Put the per-robot
profile and measured home in the private labbook. The physical replay tool
checks the profile against the run contract and pins its digest in the contract
scope. Review a fresh contract when selecting a profile or changing its contents.

For MuJoCo physics replay, pass `--embodiment-profile PATH` and
`--profile-urdf PATH`. The second argument identifies the source robot model
when the scene itself uses MJCF. MuJoCo initializes the matching joints from the
measured home and checks command speed and acceleration at the selected stretch.
The G1 `rehearse` command exercises the Arm SDK guards with simulated feedback,
including the observed-speed gate. Physical Damping and mode readback belong to
the G1 adapter and robot-host procedure.
