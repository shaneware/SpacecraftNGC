"""
Noise-free dynamics pin.

With every sensor error set to zero, no wheels and no drag, the simulation must
reproduce the dynamics captured from the magnetorquer-only engine that existed
before sensors, estimators and reaction wheels were added.  Sensor noise is not
part of this pin on purpose: realistic sensors draw from their own random
streams, so noisy runs are not comparable across that change.

  python -m unittest tests.test_noise_free_pin
  python tests/test_noise_free_pin.py --capture      # rewrite tests/golden/noise_free.npz

Recaptured in Phase 7 for J2 in the truth orbit and GNSS navigation on board.  With J2
switched off and navigation handed the truth, every array matched the earlier capture.
"""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
GOLDEN = REPO / 'tests' / 'golden' / 'noise_free.npz'

from spacecraft_ngc.control.laws import FreeTumble, BdotDetumble, PDPointing
from spacecraft_ngc.estimation import RateFromGyro
from spacecraft_ngc.fidelity import Fidelity
from spacecraft_ngc.sensors import ideal_sensors
from spacecraft_ngc.physics.attitude import SpacecraftProperties
from spacecraft_ngc.physics.magnetorquer import MagnetorquerAssembly, TorqueRod, default_rods
from spacecraft_ngc.physics.orbit import OrbitalElements
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.utils.quaternions import euler_to_quat

ARRAYS = ['t', 'r_eci', 'v_eci', 'q_hist', 'omega_hist', 'B_body_hist',
          'm_cmd_hist', 'tau_hist', 'angle_error_hist', 'power_hist', 'eclipse_hist']

# An arc with no eclipse for the first 900 s, so sun-based attitude is always available.
SUNLIT = OrbitalElements(nu_deg=200.0)
Q_OFF = euler_to_quat(np.radians(30), np.radians(20), np.radians(10))
SLOW = np.array([0.002, -0.001, 0.001])


def _rods(extra=False):
    asm = MagnetorquerAssembly(default_rods())
    if extra:
        asm.add_rod(TorqueRod(location='-Y face', axis_body=np.array([0., -1., 0.]), m_max=0.35))
    return asm


# The pre-sensor engine: control once per output step, legacy integrator tolerances, no drag.
# Field fixed in ECI for truth and onboard, no disturbance torques: the pre-IGRF environment.
LEGACY_FIDELITY = Fidelity('legacy', control_dt_s=10.0, rtol=1e-6, atol=1e-8,
                           full_sensor_errors=False, drag=False, field_model='fixed_dipole')


def legacy_knowledge(vector_method='quest'):
    """Field from the magnetometer, attitude from sun + magnetometer, rate from truth."""
    return RateFromGyro(use_gyro=False, use_star_tracker=False, vector_method=vector_method,
                        reference_field='fixed_dipole')


def noise_free_config(control, extra_rods=False, vector_method='quest', **kw):
    dt_out = kw.pop('dt_out', 10.0)
    base = dict(magnetorquers=_rods(extra_rods), control=control, duration_s=600.0, dt_out=dt_out,
                sensors=ideal_sensors(), estimator=legacy_knowledge(vector_method),
                fidelity=replace(LEGACY_FIDELITY, control_dt_s=dt_out), disturbances=())
    base.update(kw)
    return SimConfig(**base)


CASES = {
    'bdot':        lambda: noise_free_config(BdotDetumble(), dt_out=5.0),
    'pd_quest':    lambda: noise_free_config(PDPointing(), q0=Q_OFF, omega0=SLOW, duration_s=900.0,
                                             orbital_elements=SUNLIT),
    'pd_triad':    lambda: noise_free_config(PDPointing(), q0=Q_OFF, omega0=SLOW, duration_s=900.0,
                                             orbital_elements=SUNLIT, vector_method='triad'),
    'none':        lambda: noise_free_config(FreeTumble(), duration_s=300.0, dt_out=5.0),
    'bdot_4rods':  lambda: noise_free_config(BdotDetumble(), extra_rods=True),
    'pd_4rods':    lambda: noise_free_config(PDPointing(), extra_rods=True, q0=Q_OFF, omega0=SLOW,
                                             orbital_elements=SUNLIT),
    'bdot_custom': lambda: noise_free_config(
        BdotDetumble(gain=2e4, settle_threshold=0.05),
        spacecraft=SpacecraftProperties(mass_kg=12.0, length_x=0.3),
        orbital_elements=OrbitalElements(sma_km=6900, inc_deg=97.5, raan_deg=40, nu_deg=120),
        solar_panel_normals=[np.array([1., 0., 0.])]),
}


def run_case(name):
    r = run_simulation(CASES[name](), rng=np.random.default_rng(0))
    out = {f'{name}.{k}': np.asarray(getattr(r, k)) for k in ARRAYS}
    out[f'{name}.settling_time_s'] = np.array(np.nan if r.settling_time_s is None else r.settling_time_s)
    return out


def run_all():
    out = {}
    for name in CASES:
        out.update(run_case(name))
    return out


class NoiseFreePin(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = dict(np.load(GOLDEN))
        cls.now = run_all()

    def test_no_eclipse_in_sun_based_cases(self):
        for name in ('pd_quest', 'pd_triad', 'pd_4rods'):
            self.assertFalse(self.golden[f'{name}.eclipse_hist'].any(), name)

    def test_values_match(self):
        bad = []
        for k, g in self.golden.items():
            n = self.now.get(k)
            if n is None or g.shape != n.shape or not np.allclose(g, n, rtol=1e-9, atol=1e-12,
                                                                    equal_nan=True):
                bad.append(f'{k}: ' + ('missing' if n is None else
                                       f'shape {g.shape}->{n.shape}' if g.shape != n.shape else
                                       f'max|Δ|={np.nanmax(np.abs(g - n))}'))
        self.assertFalse(bad, '\n' + '\n'.join(bad))


if __name__ == '__main__':
    if '--capture' in sys.argv:
        data = run_all()
        np.savez_compressed(GOLDEN, **data)
        print(f'captured {len(data)} arrays -> {GOLDEN}')
    else:
        unittest.main()
