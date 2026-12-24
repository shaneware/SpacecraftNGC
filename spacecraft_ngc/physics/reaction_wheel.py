"""
Reaction wheels: torque by momentum exchange.

A wheel's motor applies torque u to the rotor; the rotor applies −u back to the
bus.  The wheel's stored momentum h changes as ḣ = u, and the bus feels −u along
the wheel axis.  Total momentum (bus + wheels) only changes through EXTERNAL
torques (magnetorquers, drag), which is why wheels eventually saturate and the
magnetorquers must "dump" momentum.

Limits that make commanded ≠ delivered:
  • torque limit  |u| ≤ tau_max (motor current limit)
  • momentum limit |h| ≤ h_max (top wheel speed): a saturated wheel cannot
    accelerate further in that direction.
"""

from dataclasses import dataclass, field

import numpy as np

from ..catalog import datasheet


@dataclass
class ReactionWheel:
    location: str           = 'Internal X-axis'
    axis_body: np.ndarray   = field(default_factory=lambda: np.array([1., 0., 0.]))
    h_max: float            = 0.050    # N·m·s
    tau_max: float          = 0.007    # N·m
    product: str            = 'Blue Canyon Technologies RWP050'
    position_body: np.ndarray = field(default_factory=lambda: np.zeros(3))

    @classmethod
    def from_datasheet(cls, product: str, location: str, axis_body, position_body=(0., 0., 0.)):
        ds = datasheet(product)
        return cls(location=location, axis_body=np.asarray(axis_body, float),
                   h_max=ds.value('h_max_Nms'), tau_max=ds.value('tau_max_Nm'),
                   product=product, position_body=np.asarray(position_body, float))


def default_wheels() -> list[ReactionWheel]:
    """Three orthogonal RWP050 wheels at the bus center."""
    return [ReactionWheel.from_datasheet('Blue Canyon Technologies RWP050', f'Internal {a}-axis', ax)
            for a, ax in (('X', (1., 0., 0.)), ('Y', (0., 1., 0.)), ('Z', (0., 0., 1.)))]


class WheelAssembly:
    """The wheels mounted on the spacecraft (configuration only; momentum lives in the sim state)."""

    def __init__(self, wheels: list[ReactionWheel] = None):
        self.wheels: list[ReactionWheel] = list(wheels or [])

    def add_wheel(self, wheel: ReactionWheel):
        self.wheels.append(wheel)

    def remove_wheel(self, index: int):
        if 0 <= index < len(self.wheels):
            self.wheels.pop(index)

    def clear(self):
        self.wheels.clear()

    @property
    def axes(self) -> np.ndarray:
        """3 × n matrix of wheel spin axes (body frame)."""
        return np.column_stack([w.axis_body for w in self.wheels]) if self.wheels else np.zeros((3, 0))

    def deliver(self, u_commanded: np.ndarray, h: np.ndarray) -> np.ndarray:
        """
        Motor torque each wheel actually applies (ḣ = u; the bus feels −A·u) for the flight
        software's per-wheel command, limited by each wheel's torque and momentum limits.
        The flight software allocates (fsw/allocation.py); the hardware only saturates.
        """
        if not self.wheels:
            return np.zeros(0)
        tau_max = np.array([w.tau_max for w in self.wheels])
        return self.momentum_rate(np.clip(u_commanded, -tau_max, tau_max), h)

    def momentum_rate(self, u: np.ndarray, h: np.ndarray) -> np.ndarray:
        """ḣ actually achieved: zero for a wheel already at its momentum limit in u's direction."""
        h_max = np.array([w.h_max for w in self.wheels])
        saturated = (np.abs(h) >= h_max) & (u * h > 0)
        return np.where(saturated, 0.0, u)
