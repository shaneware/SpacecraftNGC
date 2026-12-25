"""
Ground segments: who sends commands to the spacecraft, and when.

The simulation asks the ground segment for one GroundCommand per step.  A ground
segment sees the spacecraft only during a station contact, and only through the telemetry
that has reached the ground (comms/archive.py): the latest real-time status and the events
received since the last look.  Contact starts when the first real-time status of the pass
arrives (AOS: acquisition of signal), not when the station rises.  In contact the operator
may send one command per step (the uplink).  Out of contact it can do nothing; the
spacecraft runs on its own and on the time-tagged commands it already holds.

    DirectGround         no operations: hold a fixed attitude (q_desired).  Direct runs.
    ScriptedGround       a fixed list of commands, each sent at the first contact after
                         its time: tests and what-if studies.
    MissionOperations    an operator following the mission phases (ops/phases.py).

To add one: a frozen dataclass with `stations` and start(cfg) -> GroundRun.
"""

from dataclasses import dataclass, field

import numpy as np

from ..comms.archive import Downlink
from ..fsw.messages import AdcsMode, CommandStatus, FswEvent, GroundCommand, Opcode, SystemMode, Telemetry
from .ground import GROUND_STATIONS


def ground_command(seq: int, opcode: Opcode, exec_time: float = 0.0, system_mode=SystemMode.SAFE,
                   adcs_mode=AdcsMode.DIRECT, arg=(0.0, 0.0, 0.0, 0.0)) -> GroundCommand:
    return GroundCommand(has_command=True, cmd_seq=seq % 256, opcode=opcode, exec_time=float(exec_time),
                         system_mode=system_mode, adcs_mode=adcs_mode, arg=np.array(arg, float))


def describe(cmd: GroundCommand) -> str:
    op = cmd.opcode
    if op == Opcode.SET_SYSTEM_MODE:
        what = f'SET_SYSTEM_MODE {cmd.system_mode.name}'
    elif op == Opcode.SET_ADCS_MODE:
        what = f'SET_ADCS_MODE {cmd.adcs_mode.name}'
    elif op == Opcode.IMAGE_TARGET:
        a = cmd.arg
        what = f'IMAGE_TARGET ({a[0]:.2f}°, {a[1]:.2f}°) for {a[3]:.0f} s'
    elif op == Opcode.START_CALIBRATION:
        what = f'START_CALIBRATION {cmd.arg[0]:.0f} s'
    else:
        what = op.name
    when = 'now' if cmd.exec_time == 0.0 else f'at t = {cmd.exec_time:.0f} s'
    return f'#{cmd.cmd_seq} {what}, {when}'


class GroundRun:
    """Per-run state of a ground segment.  Subclasses override `operate`."""

    def __init__(self, cfg, q_target=None):
        self.cfg = cfg
        self.q_target = np.asarray(cfg.q_desired if q_target is None else q_target, float)
        self.log: list[tuple[float, str]] = []     # operations log: (t, text)
        self.outbox: list[GroundCommand] = []      # commands waiting for an uplink slot
        self.seq = 0
        self.done = False                          # the run may stop (mission phases complete)
        self.phase = 0                             # mission phase now (0: none)
        self.contacts = 0                          # contacts so far
        self._in_contact = False

    def send(self, opcode: Opcode, t: float, why: str = '', **kw):
        self.seq += 1
        cmd = ground_command(self.seq, opcode, **kw)
        self.outbox.append(cmd)
        self.log.append((t, f'queue {describe(cmd)}' + (f': {why}' if why else '')))

    def observe(self, t: float, tlm: Telemetry):
        """Every step, the simulation's view (not the operator's): mission bookkeeping."""

    def operate(self, d: Downlink):
        """In contact: read the downlink, queue commands."""

    def step(self, t: float, downlink: Downlink | None) -> GroundCommand:
        cmd = None
        if downlink is not None:
            if not self._in_contact:
                self.contacts += 1
                self.log.append((t, f'AOS {downlink.station}'))
            self._acknowledgements(downlink)
            self.operate(downlink)
            if self.outbox:
                cmd = self.outbox.pop(0)
                self.log.append((t, f'uplink {describe(cmd)}'))
        elif self._in_contact:
            self.log.append((t, 'LOS'))
        self._in_contact = downlink is not None
        out = cmd if cmd is not None else GroundCommand()
        out.q_target = self.q_target
        out.in_contact = downlink is not None
        return out

    def _acknowledgements(self, d: Downlink):
        """Command acknowledgements among the events received: in real time, or played back from
        the recorder for commands that ran out of contact."""
        for e in d.events:
            if e.kind == FswEvent.COMMAND:
                self.log.append((d.t, f'ack #{e.arg}: {CommandStatus(e.detail).name}'))


@dataclass(frozen=True)
class DirectGround:
    """No operations: the spacecraft holds q_desired.  Contacts are tracked if stations are given."""
    stations: tuple = ()

    def start(self, cfg) -> GroundRun:
        return GroundRun(cfg)


@dataclass(frozen=True)
class Scripted:
    """One command of a script."""
    at_s: float                  # send at the first contact (or step, if no contact is needed) at or after this
    opcode: Opcode
    exec_time: float = 0.0
    system_mode: SystemMode = SystemMode.SAFE
    adcs_mode: AdcsMode = AdcsMode.DIRECT
    arg: tuple = (0.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class ScriptedGround:
    script: tuple = ()
    stations: tuple = field(default_factory=lambda: tuple(GROUND_STATIONS.values())[:2])
    need_contact: bool = True    # False: send at the time even out of contact (tests)

    def start(self, cfg) -> GroundRun:
        return _ScriptRun(cfg, self)


class _ScriptRun(GroundRun):
    def __init__(self, cfg, seg: ScriptedGround):
        super().__init__(cfg)
        self.pending = sorted(seg.script, key=lambda s: s.at_s)
        self.need_contact = seg.need_contact

    def _due(self, t):
        while self.pending and self.pending[0].at_s <= t:
            s = self.pending.pop(0)
            self.send(s.opcode, t, exec_time=s.exec_time, system_mode=s.system_mode, adcs_mode=s.adcs_mode,
                      arg=s.arg)

    def operate(self, d):
        self._due(d.t)

    def step(self, t, downlink):
        if self.need_contact:
            return super().step(t, downlink)
        self._due(t)
        cmd = self.outbox.pop(0) if self.outbox else GroundCommand()
        cmd.q_target, cmd.in_contact = self.q_target, downlink is not None
        if cmd.has_command:
            self.log.append((t, f'uplink {describe(cmd)}'))
        return cmd
