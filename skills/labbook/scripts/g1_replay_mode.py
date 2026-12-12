"""Read the paired locomotion FSM fields from the G1 humanoid sport-state topic."""

from contextlib import contextmanager
from dataclasses import dataclass
import time

import cyclonedds.idl as idl
import cyclonedds.idl.annotations as annotate
import cyclonedds.idl.types as types
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber


# The Python SDK only ships the quadruped binding. Match MoissanClub/demos'
# handshake/sport_mode_state.py to subscribe to the humanoid wire type.
@dataclass
@annotate.final
@annotate.autoid("sequential")
class SportModeState_(idl.IdlStruct, typename="unitree_hg.msg.dds_.SportModeState_"):
    fsm_id: types.uint32
    fsm_mode: types.uint32
    task_id: types.uint32
    task_time: types.float32


@contextmanager
def sport_mode_reader(cfg):
    ChannelFactoryInitialize(cfg.domain_id, cfg.network_interface)
    subscriber = ChannelSubscriber("rt/sportmodestate", SportModeState_)
    latest = None

    def receive(sample):
        nonlocal latest
        latest = (time.monotonic(), (sample.fsm_id, sample.fsm_mode))

    def read():
        sample = latest
        if sample is not None and time.monotonic() - sample[0] <= 0.25:
            return sample[1]
        return None

    try:
        subscriber.Init(receive)
        yield read
    finally:
        subscriber.Close()
