"""
Simulation fidelity: how much physics and how fine a time step.

  Quick    — ConOps planning.  2 s control step, loose integrator, sensors
             with white noise only, no drag, IGRF dipole term only.  About 3×
             faster than Standard.
  Standard — Realistic default.  1 Hz flight software, full sensor error
             models (biases, drift, misalignment), drag, full IGRF (degree 13).
  High     — Operational picture.  10 Hz flight software, tight integrator.
             Several times slower than Standard.

What a step size changes: the controller acts only once per control step, so a
coarse step delays every correction and can make fast loops (wheels, high gains)
oscillate or go unstable; sensors faster than the control rate are only read
once per step.  Example: wheel PD pointing is stable at a 2 s step but diverges at
5 s, because Kd·dt/I approaches 1 and the held command overshoots.  The integrator tolerance sets how faithfully the dynamics
between steps are followed.
"""

from dataclasses import dataclass

from .params import param
from .physics.geomagnetic import FIELD_MODELS


@dataclass(frozen=True)
class Fidelity:
    name: str = 'Standard'
    control_dt_s: float = param(1.0, 'Flight-software step (s)')
    rtol: float = param(1e-6, 'Integrator relative tolerance')
    atol: float = param(1e-8, 'Integrator absolute tolerance')
    full_sensor_errors: bool = param(True, 'Full sensor error models')
    drag: bool = param(True, 'Atmospheric drag')
    field_model: str = param('igrf13', 'Geomagnetic field (truth)', choices=tuple(FIELD_MODELS))


FIDELITIES: dict[str, Fidelity] = {f.name: f for f in (
    Fidelity('Quick', control_dt_s=2.0, rtol=1e-4, atol=1e-6, full_sensor_errors=False, drag=False,
             field_model='igrf1'),
    Fidelity('Standard'),
    Fidelity('High', control_dt_s=0.1, rtol=1e-8, atol=1e-10),
)}

# Flight-software rate choices offered in the GUI (Hz); 'Fidelity default' uses control_dt_s.
FSW_RATES_HZ = (0.5, 1.0, 2.0, 5.0, 10.0)
FSW_RATE_DEFAULT = 'Fidelity default'

FIDELITY_NOTES = {
    'Quick': 'ConOps planning: 2 s steps, white sensor noise only, no drag, dipole field.',
    'Standard': 'Realistic default: 1 Hz flight software, full sensor errors, drag, full IGRF.',
    'High': 'Operational picture: 10 Hz flight software, tight integrator, full IGRF (slow).',
}
