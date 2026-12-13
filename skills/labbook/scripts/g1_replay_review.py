"""Interactive, offline review of a G1 arm replay setup."""
import json
import os
from pathlib import Path
import sys
import tempfile


def confirm(question, details=None):
    while True:
        options = "[y/N/details]" if details else "[y/N]"
        answer = input(f"{question} {options} ").strip().lower()
        if details and answer in {"d", "details"}:
            print(details)
            continue
        if answer in {"y", "yes"}:
            return
        if answer in {"", "n", "no", "q"}:
            raise ValueError("Review cancelled. No approval saved.")
        print("Enter y to confirm or press Enter to stop.")


def review_setup(contract, damping_path, joint_keys):
    if not sys.stdin.isatty():
        raise ValueError("Open review in an interactive terminal on PC2.")
    scope = contract["replay_scope"]
    stage = scope["stage"]
    cfg = contract["arm_sdk"]
    handoff = scope["normal_handoff"]
    print(f"\nReview {stage} · {scope['label']} · robot {contract['robot_serial']}")
    print("This saves a setup for repeat runs. The robot stays under its current controller.")
    print(contract["mode_and_manufacturer_procedure"])
    if stage == "replay":
        print(f"Trajectory duration multiplier: {scope['stretch']:g}")
    print(f"Return target: {handoff.get('home_position_id', 'zero arm pose')}")
    print(f"\nRobot setup\n{contract['firmware']}\n{contract['payload_and_tool_model']}")
    print(contract["support_and_stop_procedure"])
    print("PC2 must be the only arm publisher. Stock control must own the legs and waist.")
    confirm("Can you confirm this robot, payload, support, stop arrangement and control ownership?")
    contract.update(robot_side_execution_confirmed=True, exclusive_arm_publisher_confirmed=True,
                    stock_lower_body_owner_confirmed=True)

    if stage == "hold":
        print(f"\nHold travel {cfg['max_displacement']:g} rad from acquisition")
    else:
        limits = contract["motion_limits"]
        print(f"\nApproach and return within joint ranges at up to {limits['transition_velocity_rad_s']:g} rad/s"
              f" and {limits['transition_acceleration_rad_s2']:g} rad/s²."
              f" Target {limits['target_duration_s']:g} elapsed seconds each way, longer if limited by rates or tracking.")
        print(f"At the first pose, the allowed trace excursion is {limits['trace_displacement_rad']:g} rad"
              " per joint from frame one.")
    print(f"SDK command speed ceiling {cfg['max_velocity']:g} rad/s · acceleration {cfg['max_acceleration']:g} rad/s²")
    print(f"Tracking error {cfg['max_tracking_error']:g} rad · measured speed {cfg['max_measured_velocity']:g} rad/s"
          f" · tilt {cfg['max_tilt_rad']:g} rad · feedforward limit {cfg['max_feedforward']:g} Nm")
    print("Gravity model:", cfg['gravity_urdf'] or 'disabled')
    details = ["Joint                 Home rad    Range rad           Kp     Kd   Limit Nm"]
    for key, home, lo, hi, kp, kd, torque in zip(joint_keys, handoff["home_target_rad"], cfg["lower"],
                                                  cfg["upper"], cfg["kp"], cfg["kd"], cfg["torque_limits"], strict=True):
        details.append(f"{key[1:-2]:20} {home:8.4f}   {lo:6.3f} .. {hi:6.3f}   {kp:4g}   {kd:4g}   {torque:5g}")
    if contract.get("operator_notes"):
        print(contract["operator_notes"])
    if contract.get("offline_test", {}).get("outcome"):
        print(contract["offline_test"]["outcome"])
    print(f"Kp {min(cfg['kp']):g}–{max(cfg['kp']):g} · Kd {min(cfg['kd']):g}–{max(cfg['kd']):g}"
          f" · torque limits {min(cfg['torque_limits']):g}–{max(cfg['torque_limits']):g} Nm")
    confirm("Approve the arm settings and return to stock? Enter details for each joint.", "\n".join(details))
    contract.update(gains_limits_and_gravity_reviewed=True, normal_return_and_release_reviewed=True)

    print(f"\nEmergency action · {damping_path}\nS or Ctrl-C requests whole-robot Damping."
          " A lost connection or stopped process can prevent that request.")
    confirm("Have you reviewed this Damping executable and its effect on support?")
    contract["emergency_damping"]["reviewed"] = True
    if stage == "hold":
        confirm("Approve testing the uncommanded waist during this hold and accept the loss-of-control limitations?")
        contract.update(initial_hold_uncommanded_waist_test_approved=True,
                        initial_hold_failure_response_limitations_accepted=True)
    else:
        confirm("Has physical testing verified the behavior of the uncommanded waist?")
        contract["uncommanded_waist_semantics_verified"] = True
        confirm("Accept the stated limits of recovery after connection loss or process death?")
        contract["packet_loss_and_process_death_limitations_accepted"] = True
    while True:
        name = input("Reviewer name (Enter cancels): ").strip()
        if not name:
            raise ValueError("Review cancelled. No approval saved.")
        if name.casefold() not in {"y", "yes", "n", "no"}:
            break
        print("Type your name here, for example your lab username.")
    contract.update(reviewer=name, reviewed=True)


def save_review(path, contract):
    # Publish only a complete document and never replace an existing approval.
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write((json.dumps(contract, indent=2, allow_nan=False) + "\n").encode())
            stream.flush()
            os.link(temporary, path)
        finally:
            temporary.unlink()
