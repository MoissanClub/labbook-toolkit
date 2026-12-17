"""G1 feedback acquisition shared by replay and subscriber-only diagnostics.

One LowState callback per stream. Own every vector before returning to DDS.
There are no command publishers, replay policies or file writers here.
"""
from contextlib import contextmanager
from itertools import count
import time
from typing import NamedTuple


class Motor(NamedTuple):
    q: float
    dq: float
    tau_est: float


class IMU(NamedTuple):
    quaternion: tuple
    rpy: tuple
    gyroscope: tuple | None
    accelerometer: tuple | None


class ModeSample(NamedTuple):
    received: float
    unix_ns: int
    pair: tuple

    @classmethod
    def read(cls, message):
        return cls(time.monotonic(), time.time_ns(), (int(message.fsm_id), int(message.fsm_mode)))


def mode_fields(latest, now, begin, max_age):
    """Keep the asynchronous sport packet's receipt distinct from the read."""
    if latest is None:
        received = unix_ns = pair = age = None
        status = "missing"
    else:
        stamp, unix_ns, pair = latest
        received, age = stamp - begin, now - stamp
        status = "fresh" if age <= max_age else "stale"
    return dict(pair=pair, status=status, received_host_s=received, received_unix_ns=unix_ns,
                read_host_s=now - begin, age_s=age, max_age_s=max_age)


def mode_snapshot(reader, begin):
    if hasattr(reader, "snapshot"):
        return reader.snapshot(begin)
    if reader is None:
        return mode_fields(None, time.monotonic(), begin, None)
    return dict(pair=reader(), status="synthetic", read_host_s=time.monotonic() - begin,
                received_host_s=None, received_unix_ns=None, age_s=None, max_age_s=None)


def _vector(imu, name):
    value = getattr(imu, name, None)
    return None if value is None else tuple(map(float, value))


def body_measurement(state):
    """The 29 body slots exclude the arm weight and any spare SDK slots."""
    motors = state.motor_state[:29]
    if len(motors) != 29:
        raise ValueError("G1 feedback is missing body motor slots.")
    return dict(body_measured_rad=[m.q for m in motors],
                body_measured_velocity_rad_s=[m.dq for m in motors],
                body_estimated_torque_nm=[m.tau_est for m in motors],
                pelvis_quaternion_wxyz=list(state.imu_state.quaternion))


def sensor_fields(state):
    """Also accepts raw state from older SDK guards that need the original DDS type."""
    imu = state.imu_state
    roll, pitch, yaw = imu.rpy
    fields = dict(pelvis_roll_rad=float(roll), pelvis_pitch_rad=float(pitch),
                  pelvis_yaw_rad=float(yaw), **body_measurement(state))
    for name in ("gyroscope", "accelerometer"):
        vector = getattr(imu, name, None)
        if vector is not None:
            fields[name] = list(vector)
    return fields


MOTOR_FIELDS = ("ddq", "temperature", "vol", "mode", "motorstate", "sensor", "reserve")


def motor_details(motors):
    """Own optional SDK fields in body order. Missing is distinct from zero."""
    def copy(value):
        if value is None or isinstance(value, (int, float)):
            return value
        return tuple(value)

    return tuple((key, tuple(copy(getattr(m, key, None)) for m in motors[:29]))
                 for key in MOTOR_FIELDS if any(hasattr(m, key) for m in motors[:29]))


def imu_fields(imu):
    return {name: _vector(imu, name) for name in
            ("quaternion", "rpy", "gyroscope", "accelerometer")} | {
                "temperature": getattr(imu, "temperature", None)}


def lowcmd_fields(message):
    """Passively observed bus traffic. Neither publisher nor application is known."""
    motors = message.motor_cmd
    if len(motors) < 29:
        raise ValueError("LowCmd is missing body slots")
    return dict(mode_pr=int(message.mode_pr), mode_machine=int(message.mode_machine),
                crc=int(message.crc), reserve=tuple(message.reserve),
                motor_cmd={name: tuple(getattr(m, name) for m in motors)
                           for name in ("mode", "q", "dq", "kp", "kd", "tau", "reserve")})


def arm_sdk_fields(message):
    """Preserve the wire fields, plus the same 14-joint view as the local writer."""
    if len(message.motor_cmd) != 35:
        raise ValueError("G1 Arm SDK expects 35 LowCmd slots including weight slot 29")
    return {**lowcmd_fields(message), **command_fields(message, range(15, 29), 29)}


def lowstate_envelope(message):
    """Copy packet-level context before DDS can reuse the message."""
    result = {k: tuple(getattr(message, k)) for k in ("version", "reserve", "wireless_remote")
              if getattr(message, k, None) is not None}
    if hasattr(message, "crc"):
        result["crc"] = int(message.crc)
    return result


def odometry_fields(message):
    """Raw unitree_go odometry estimate. Frame and foot semantics are unverified."""
    return dict(stamp_sec=int(message.stamp.sec), stamp_nanosec=int(message.stamp.nanosec),
                position=tuple(message.position), velocity=tuple(message.velocity),
                yaw_speed=message.yaw_speed, error_code=int(message.error_code),
                imu=imu_fields(message.imu_state), foot_force_raw=_vector(message, "foot_force"))


class Observation(NamedTuple):
    """Immutable SDK-compatible sample. observation_id is local to this stream."""
    tick: int
    mode_pr: int
    mode_machine: int
    motor_state: tuple
    imu_state: IMU
    observation_id: int
    received: float
    fsm_items: tuple
    simulation: tuple | None
    motor_extras: tuple = ()
    imu_temperature: int | None = None

    def __deepcopy__(self, memo):
        return self

    def fields(self, begin):
        # Serialize outside the SDK callback. Event FSM and feedback FSM can differ.
        return dict(observation_id=self.observation_id, robot_tick=self.tick,
                    host_state_received_s=self.received - begin,
                    mode_pr=self.mode_pr, mode_machine=self.mode_machine, **sensor_fields(self))

    def trace_fields(self, begin):
        fields = self.fields(begin)
        fields["fsm"] = dict(self.fsm_items)
        if self.motor_extras:
            fields["body_motor"] = dict(self.motor_extras)
        if self.imu_temperature is not None:
            fields["pelvis_imu_temperature"] = self.imu_temperature
        if self.simulation is not None:
            fields["simulation_time_s"], fields["qpos"], fields["qvel"] = self.simulation
        return fields


class G1Measurement:
    """Receive from one SDK, simulation transport or read-only DDS subscriber."""

    def __init__(self, begin, reader=None, *, monitor=None, recorder=None):
        self.begin = begin
        self.reader = reader
        self.monitor = monitor
        self.recorder = recorder
        self._ids = count()

    def receive(self, message, sim=None):
        # Read FSM at receipt, never later on the asynchronous writer thread.
        if hasattr(self.reader, "snapshot_at_receipt"):
            received, fsm = self.reader.snapshot_at_receipt(self.begin)
        else:
            received = time.monotonic()
            fsm = mode_snapshot(self.reader, self.begin)
        imu = message.imu_state
        simulation = None
        if sim is not None:
            data = sim.data
            simulation = (float(data.time), tuple(map(float, data.qpos)), tuple(map(float, data.qvel)))
        sample = Observation(
            int(message.tick), int(message.mode_pr), int(message.mode_machine),
            tuple(Motor(m.q, m.dq, m.tau_est) for m in message.motor_state),
            IMU(tuple(imu.quaternion), tuple(imu.rpy), _vector(imu, "gyroscope"), _vector(imu, "accelerometer")),
            next(self._ids), received, tuple(fsm.items()), simulation,
            motor_details(message.motor_state), getattr(imu, "temperature", None))
        if self.monitor is not None:
            self.monitor.feedback(sample)
        if self.recorder is not None:
            self.recorder.observation(sample)
        return sample


@contextmanager
def subscribe_lowstate(measurement, on_error):
    """Subscribe after DDS initialization. No Arm SDK or control loop required."""
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    def receive(message):
        try:
            measurement.receive(message)
        except Exception as error:
            on_error(error)

    subscriber = ChannelSubscriber("rt/lowstate", LowState_)
    try:
        subscriber.Init(receive, 1)
        yield
    finally:
        subscriber.Close()


def command_fields(command, slots, weight_slot):
    """Copy a local SDK request before the publisher reuses the packet."""
    motors = [command.motor_cmd[i] for i in slots]
    return dict(mode="arm_sdk", mode_pr=int(command.mode_pr), mode_machine=int(command.mode_machine),
                arm_weight=float(command.motor_cmd[weight_slot].q),
                joint_targets=[float(m.q) for m in motors],
                target_velocities_rad_s=[float(m.dq) for m in motors],
                feedforward_torques_nm=[float(m.tau) for m in motors],
                kp=[float(m.kp) for m in motors], kd=[float(m.kd) for m in motors])


def measured_positions(robot, keys):
    """Keep the SDK's own freshness and fault checks on every control read."""
    import numpy as np

    state = robot.observation()
    return np.array([state[key] for key in keys])


def sample_feedback(robot, keys, dq_keys, begin):
    """One coherent SDK read for both runners, with separate feedback and read clocks."""
    import numpy as np

    with robot.lock:
        state = robot.observation()
        observed_at = time.monotonic() - begin
        tick = robot.tick
        feedback = robot.state
        received_at = robot.state_at - begin
        weight = robot.transport.last_active_weight
        timing = {}
        if getattr(robot.transport, "last_write_finished", None) is not None:
            timing = {"sdk_write_count": robot.transport.write_count,
                      "sdk_last_write_started_s": robot.transport.last_write_started - begin,
                      "sdk_last_write_finished_s": robot.transport.last_write_finished - begin}
        if getattr(getattr(robot.transport, "capture", None), "measurement", None):
            # Control reads may repeat the same DDS packet. Preserve the join keys only.
            q = np.array([state[k] for k in keys])
            dq = np.array([state[k] for k in dq_keys])
            return q, dq, dict(host_observation_read_s=observed_at, robot_tick=tick,
                               host_state_received_s=received_at, sdk_weight=weight, **timing)
        applied = robot.previous.tolist()
        if isinstance(feedback, Observation):
            body = feedback.fields(begin)
        else:
            # Legacy SDK callbacks retain raw packets. Never guess an observation ID.
            body = dict(host_state_received_s=received_at, robot_tick=tick, **sensor_fields(feedback))
    q = np.array([state[k] for k in keys])
    dq = np.array([state[k] for k in dq_keys])
    sample = dict(host_observation_read_s=observed_at,
                  measured=q.tolist(), measured_velocity=dq.tolist(),
                  last_sdk_command=applied, sdk_weight=weight, **body, **timing,
                  measured_torque=[state[k.removesuffix(".q") + ".tau"] for k in keys])
    return q, dq, sample
