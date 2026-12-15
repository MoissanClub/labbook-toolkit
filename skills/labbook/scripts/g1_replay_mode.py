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


class SportModeReader:
    """Keep the raw pair and PC receipt clocks together, even after expiry."""

    max_age_s = 0.25

    def __init__(self):
        self.latest = None

    def receive(self, sample):
        self.latest = (time.monotonic(), time.time_ns(), (sample.fsm_id, sample.fsm_mode))

    def snapshot(self, begin):
        sample = self.latest
        now = time.monotonic()
        if sample is None:
            received = unix_ns = pair = age = None
            status = "missing"
        else:
            stamp, unix_ns, pair = sample
            received = stamp - begin
            age = now - stamp
            status = "fresh" if age <= self.max_age_s else "stale"
        return dict(pair=pair, status=status, received_host_s=received, received_unix_ns=unix_ns,
                    read_host_s=now - begin, age_s=age, max_age_s=self.max_age_s)

    def __call__(self):
        sample = self.snapshot(0)
        return sample["pair"] if sample["status"] == "fresh" else None


@contextmanager
def sport_mode_reader(cfg):
    ChannelFactoryInitialize(cfg.domain_id, cfg.network_interface)
    subscriber = ChannelSubscriber("rt/sportmodestate", SportModeState_)
    reader = SportModeReader()
    try:
        subscriber.Init(reader.receive)
        yield reader
    finally:
        subscriber.Close()
