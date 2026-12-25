"""
Golden-output pin for the simulation and Monte Carlo engines.

  python -m unittest tests.test_equivalence          # compare against tests/golden/baseline.npz
  python tests/test_equivalence.py --capture          # (re)write the golden file

Each case is a deterministic run (seeded RNG, serial MC) with realistic sensors.

History of the golden file:
  • captured before the extensibility refactor, proving that refactor kept the numbers;
  • recaptured when sensor models replaced the two global noise knobs
    (mag_noise_nT, sun_noise_deg).  Each sensor now draws from its own random
    stream and has biases, drift and outages, so noisy runs are not comparable
    across that change.  tests/test_noise_free_pin.py proves the dynamics did
    not change.
  • unchanged when the flight software moved behind the message interface
    (fsw/) and IGRF and disturbance torques were added: every case here runs
    in LEGACY_ENVIRONMENT (fixed-dipole field for truth and onboard, no
    disturbance torques), so the numbers still pin the engine.  The new physics
    is tested in tests/test_environment.py.
  • recaptured when actuator allocation moved into the flight software (Phase 4) and
    quat_angle changed from 2·acos|w| to 2·atan2(|v|, |w|).  Before recapture, every
    state, command and pointing-error array matched to 1e-9; only knowledge_error_deg
    differed, by at most 4.2e-9°: the rounding that acos had added near zero angle.
  • Monte Carlo keys recaptured in Phase 5, when campaigns moved to process workers with
    SeedSequence child seeds (a campaign now repeats from its seed, no patched generator)
    and each run draws its own hardware unit.  Every single-run array matched before the
    recapture: the hardware stream, calibration and telemetry changes leave them alone.
  • recaptured in Phase 7, when the truth orbit gained J2 and the flight software began to
    navigate from GNSS fixes instead of being handed the true orbit.  Before recapture,
    with J2 switched off and the navigator replaced by the truth, every single-run array
    matched; the Monte Carlo keys could not be checked that way (their workers run in
    other processes).
"""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
GOLDEN = REPO / 'tests' / 'golden' / 'baseline.npz'

from spacecraft_ngc.physics.attitude import SpacecraftProperties
from spacecraft_ngc.physics.magnetorquer import MagnetorquerAssembly, TorqueRod, default_rods
from spacecraft_ngc.physics.orbit import OrbitalElements
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.analysis.monte_carlo import MonteCarlo, run_campaign
from spacecraft_ngc.control.laws import FreeTumble, BdotDetumble, PDPointing, PDWheels
from spacecraft_ngc.estimation import RateFromGyro
from spacecraft_ngc.fidelity import FIDELITIES
from spacecraft_ngc.physics.reaction_wheel import WheelAssembly, default_wheels
from spacecraft_ngc.sensors import default_sensors
from spacecraft_ngc.utils.quaternions import euler_to_quat

ARRAYS = ['t', 'r_eci', 'v_eci', 'q_hist', 'omega_hist', 'B_body_hist',
          'm_cmd_hist', 'tau_hist', 'angle_error_hist', 'power_hist', 'eclipse_hist',
          'm_req_hist', 'wheel_tau_req_hist', 'wheel_tau_hist', 'h_wheels_hist',
          'q_est_hist', 'omega_est_hist', 'knowledge_error_deg']


def _rods(extra=False):
    asm = MagnetorquerAssembly(default_rods())
    if extra:
        asm.add_rod(TorqueRod(location='-Y face', axis_body=np.array([0., -1., 0.]), m_max=0.35))
    return asm


# The environment these goldens were captured in: field fixed in ECI, no disturbance torques.
LEGACY_ENVIRONMENT = dict(fidelity=replace(FIDELITIES['Standard'], field_model='fixed_dipole'), disturbances=())


def _estimator(**kw):
    return RateFromGyro(reference_field='fixed_dipole', **kw)


def _cfg(control, extra_rods=False, **kw):
    base = dict(magnetorquers=_rods(extra_rods), control=control, duration_s=600.0, dt_out=10.0,
                estimator=_estimator(), **LEGACY_ENVIRONMENT)
    base.update(kw)
    return SimConfig(**base)


def _noisier_sensors():
    out = []
    for s in default_sensors():
        if s.kind == 'magnetometer':
            s = replace(s, noise_nT=200.0)
        if s.kind == 'sun_sensor':
            s = replace(s, accuracy_deg=2.0)
        out.append(s)
    return tuple(out)


Q_OFF = euler_to_quat(np.radians(30), np.radians(20), np.radians(10))
SLOW = np.array([0.002, -0.001, 0.001])

CASES = {
    'bdot_default':  lambda: (_cfg(BdotDetumble(), duration_s=600.0, dt_out=5.0), 1),
    'pd_quest':      lambda: (_cfg(PDPointing(), q0=Q_OFF, omega0=SLOW, duration_s=900.0), 2),
    'pd_triad':      lambda: (_cfg(PDPointing(), q0=Q_OFF, omega0=SLOW, duration_s=900.0,
                                   estimator=_estimator(vector_method='triad')), 3),
    'none':          lambda: (_cfg(FreeTumble(), duration_s=300.0, dt_out=5.0), 4),
    'bdot_4rods':    lambda: (_cfg(BdotDetumble(), extra_rods=True), 5),
    'pd_4rods':      lambda: (_cfg(PDPointing(), extra_rods=True, q0=Q_OFF, omega0=SLOW), 6),
    'bdot_custom':   lambda: (_cfg(BdotDetumble(gain=2e4, settle_threshold=0.05),
                                   spacecraft=SpacecraftProperties(mass_kg=12.0, length_x=0.3),
                                   orbital_elements=OrbitalElements(sma_km=6900, inc_deg=97.5,
                                                                   raan_deg=40, nu_deg=120),
                                   solar_panel_normals=[np.array([1., 0., 0.])],
                                   sensors=_noisier_sensors()), 7),
    'pd_wheels':     lambda: (_cfg(PDWheels(), q0=Q_OFF, omega0=SLOW, duration_s=600.0,
                                   wheels=WheelAssembly(default_wheels()),
                                   h_wheels0=np.array([0.01, -0.02, 0.005])), 8),
}


def run_case(name):
    cfg, seed = CASES[name]()
    r = run_simulation(cfg, rng=np.random.default_rng(seed))
    out = {f'{name}.{k}': np.asarray(getattr(r, k)) for k in ARRAYS}
    out[f'{name}.settling_time_s'] = np.array(np.nan if r.settling_time_s is None else r.settling_time_s)
    return out


def run_mc():
    """Serial, seeded MC: the campaign seed fixes every draw."""
    cfg = _cfg(BdotDetumble(), duration_s=300.0)
    mc = run_campaign(cfg, MonteCarlo(n_runs=3, max_workers=1, seed=1234))
    out = {}
    s = mc.summary()
    for k in ('convergence_rate_pct', 'rms_omega_mean', 'max_angle_mean_deg', 'mean_power_mean'):
        out[f'mc.summary.{k}'] = np.array(s[k])
    for key in ('angle_error', 'omega', 'power'):
        for part, arr in zip(('t', 'lo', 'med', 'hi'), mc.percentile_band(key)):
            out[f'mc.band.{key}.{part}'] = arr
    for i, r in enumerate(mc.runs):
        out[f'mc.run{i}.omega'] = r.omega
    return out


def run_all():
    out = {}
    for name in CASES:
        out.update(run_case(name))
    out.update(run_mc())
    return out


class GoldenEquivalence(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = dict(np.load(GOLDEN))
        cls.now = run_all()

    def test_same_keys(self):
        self.assertEqual(sorted(self.golden), sorted(self.now))

    def test_values_match(self):
        bad = []
        for k, g in self.golden.items():
            n = self.now[k]
            if g.shape != n.shape or not np.allclose(g, n, rtol=1e-9, atol=1e-12, equal_nan=True):
                diff = (np.nanmax(np.abs(g - n)) if g.shape == n.shape else f'shape {g.shape}->{n.shape}')
                bad.append(f'{k}: max|Δ|={diff}')
        self.assertFalse(bad, '\n' + '\n'.join(bad))


if __name__ == '__main__':
    if '--capture' in sys.argv:
        GOLDEN.parent.mkdir(parents=True, exist_ok=True)
        data = run_all()
        np.savez_compressed(GOLDEN, **data)
        print(f'captured {len(data)} arrays -> {GOLDEN}')
    else:
        unittest.main()
