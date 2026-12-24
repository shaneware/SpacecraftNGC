"""
Onboard command handling: time-tagged commands from the ground.

Operations uplink commands during a station contact and the spacecraft runs them later,
out of contact, at the times they carry.  The flight software:

  1. checks each command on receipt: a known opcode, arguments in range, room in the
     queue, an execution time not already past.  A failure is answered at once
     (REJECTED_...), so operators see it while the contact lasts;
  2. stores accepted commands in a fixed queue of COMMAND_QUEUE slots;
  3. each step, runs every command whose time has come, earliest first (ties: in order
     of arrival).  Whether it can run then (mode, battery, constraints) is checked at
     execution (flight.py), because those depend on the state at that moment.

Every outcome is reported in Telemetry (cmd_last_seq, cmd_last_status) and as an event.
Entering SAFE flushes the queue: a plan made for a healthy spacecraft must not run on
a faulty one.

exec_time = 0 means "on receipt".
"""

from dataclasses import dataclass

import numpy as np

from .messages import COMMAND_QUEUE, AdcsMode, CommandStatus as C, GroundCommand, Opcode, SystemMode

PAST_TOLERANCE_S = 1.0           # a command due less than this ago still runs


@dataclass
class Stored:
    seq: int
    opcode: Opcode
    exec_time: float
    system_mode: SystemMode
    adcs_mode: AdcsMode
    arg: np.ndarray
    order: int                   # arrival count: breaks ties between equal times


def check(cmd: GroundCommand, t: float) -> C:
    """Receipt checks; ACCEPTED or the reason for rejection."""
    a = cmd.arg
    if cmd.exec_time != 0.0 and cmd.exec_time < t - PAST_TOLERANCE_S:
        return C.REJECTED_IN_PAST
    op = cmd.opcode
    if op == Opcode.IMAGE_TARGET:
        ok = -90.0 <= a[0] <= 90.0 and -360.0 <= a[1] <= 360.0 and -500.0 <= a[2] <= 9000.0 and 0.0 < a[3] <= 600.0
    elif op == Opcode.START_CALIBRATION:
        ok = 0.0 < a[0] <= 7200.0
    elif op == Opcode.SET_INERTIAL_TARGET:
        ok = np.linalg.norm(a) > 0.5
    else:
        ok = op != Opcode.NONE
    return C.ACCEPTED if ok else C.REJECTED_BAD_ARGUMENT


class CommandQueue:
    def __init__(self):
        self.slots: list = [None] * COMMAND_QUEUE
        self.arrivals = 0

    def __len__(self):
        return sum(s is not None for s in self.slots)

    def receive(self, cmd: GroundCommand, t: float) -> C:
        status = check(cmd, t)
        if status != C.ACCEPTED:
            return status
        for i, slot in enumerate(self.slots):
            if slot is None:
                self.slots[i] = Stored(cmd.cmd_seq, cmd.opcode, cmd.exec_time, cmd.system_mode, cmd.adcs_mode,
                                       np.array(cmd.arg, float), self.arrivals)
                self.arrivals += 1
                return C.ACCEPTED
        return C.REJECTED_QUEUE_FULL

    def pop_due(self, t: float):
        """The earliest command due at t, removed from the queue; None if none is due."""
        best = -1
        for i, s in enumerate(self.slots):
            if s is not None and s.exec_time <= t:
                if best < 0 or (s.exec_time, s.order) < (self.slots[best].exec_time, self.slots[best].order):
                    best = i
        if best < 0:
            return None
        s, self.slots[best] = self.slots[best], None
        return s

    def clear(self):
        self.slots = [None] * COMMAND_QUEUE
