"""
Flight-software events in words: one line per event, as an operator's event log shows it.

Telemetry carries an event as three numbers (kind, arg, detail); messages.toml says what
arg and detail mean for each kind.  The GUI's operations log and the anomaly drills both
read events through describe().
"""

from .messages import AdcsMode, CommandStatus, FswEvent, Monitor, Reason, SystemMode, Unit


def _unit(u: int) -> str:
    return Unit(u).label if u < len(Unit) else '-'


def describe(kind, arg: int, detail: int) -> tuple[str, bool]:
    """(text, is_fault) for one event."""
    kind = FswEvent(kind)
    if kind == FswEvent.SYSTEM_MODE:
        return f'system mode {SystemMode(arg).name}  ({Reason(detail).name})', False
    if kind == FswEvent.ADCS_MODE:
        return f'ADCS mode {AdcsMode(arg).name}  ({Reason(detail).name})', False
    if kind == FswEvent.FAULT:
        return f'FAULT {Monitor(arg).name}  ({_unit(detail)})', True
    if kind == FswEvent.COMMAND:
        return f'command #{arg}: {CommandStatus(detail).name}', False
    if kind == FswEvent.PAYLOAD:
        return f'payload {"on" if arg else "off"}', False
    if kind == FswEvent.UNIT_RESET:
        return f'power cycle: {_unit(arg)}', True
    if kind == FswEvent.UNIT_RECOVERED:
        return f'back in use after its power cycle: {_unit(arg)}', False
    return kind.name, False
