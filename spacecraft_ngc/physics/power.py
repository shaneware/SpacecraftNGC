"""
Electrical power: solar array, battery, loads.  A simple energy balance.

    dE/dt = P_array − P_loads,      0 ≤ E ≤ capacity,      SOC = E / capacity

Array power is the peak power times the cosine of the Sun angle on the array, zero
in eclipse.  Loads are a constant bus baseline plus what the spacecraft is doing:
ADCS electronics and sensors, one figure per wheel, rods in proportion to their
dipole, the payload while powered, the transmitter during ground contacts.

Not modeled: battery voltage and charge efficiency, temperature, array degradation,
charge-rate limits.  The power system reports the state of charge to the flight
software (SensorFrame.eps_soc); the flight software uses it to choose modes.

Default values are for a 6U with a body-mounted array on its largest face.  They are
assumptions, not datasheet values:
  • array: 0.24 m × 0.34 m face, 30% triple-junction cells, 85% packing, 1361 W/m²
    → 0.0816 × 1361 × 0.30 × 0.85 ≈ 28 W;
  • battery: 77 Wh, two common 6U battery packs;
  • loads: class-typical CubeSat figures.
"""

from dataclasses import dataclass

import numpy as np

from ..params import param


@dataclass(frozen=True)
class PowerSystem:
    capacity_Wh: float = param(77.0, 'Battery capacity (Wh)', hint='  ← assumed: two 6U packs')
    soc0: float = param(0.6, 'Initial state of charge (0–1)')
    array_W: float = param(28.0, 'Array power at normal Sun (W)', hint='  ← assumed: 0.08 m², 30% cells')
    base_W: float = param(5.0, 'Bus baseline load (W)', hint='  ← computer, power system, receiver, heaters')
    adcs_W: float = param(2.5, 'ADCS electronics and sensors (W)')
    wheel_W: float = param(0.5, 'Per reaction wheel (W)')
    rod_W: float = param(0.4, 'Per rod at full dipole (W)')
    payload_W: float = param(7.0, 'Payload while powered (W)', hint='  ← MultiScape100 imaging mode')
    transmitter_W: float = param(6.0, 'Transmitter during contacts (W)')

    def start(self) -> 'Battery':
        return Battery(self)


class Battery:
    """Per-run energy state."""

    def __init__(self, ps: PowerSystem):
        self.ps = ps
        self.energy_Wh = ps.soc0 * ps.capacity_Wh

    @property
    def soc(self) -> float:
        return self.energy_Wh / self.ps.capacity_Wh

    def loads_W(self, n_wheels: int, rod_fraction: float, payload_on: bool, transmitting: bool) -> float:
        """Total load.  n_wheels: wheels powered (wheel_switches).
        rod_fraction: Σ |dipole_i| / m_max_i over the rods."""
        ps = self.ps
        return (ps.base_W + ps.adcs_W + n_wheels * ps.wheel_W + rod_fraction * ps.rod_W
                + (ps.payload_W if payload_on else 0.0) + (ps.transmitter_W if transmitting else 0.0))

    @staticmethod
    def wheel_switches(torque_cmd, h) -> np.ndarray:
        """Which wheels are switched on: commanded, or still spinning (safe mode switches idle,
        stopped wheels off).  The EPS reports these switches in housekeeping, so the ground
        compares the load against the switches as they were, not as an analog suggests."""
        return (np.asarray(torque_cmd) != 0.0) | (np.abs(h) > 1e-6)

    def step(self, array_fraction: float, load_W: float, dt: float) -> float:
        """Integrate over dt seconds; array_fraction = cos(Sun angle on the array), 0 in eclipse.  Returns P_array."""
        p_in = self.ps.array_W * max(0.0, array_fraction)
        self.energy_Wh = float(np.clip(self.energy_Wh + (p_in - load_W) * dt / 3600.0, 0.0, self.ps.capacity_Wh))
        return p_in
