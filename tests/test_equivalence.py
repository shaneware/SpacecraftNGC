"""
Golden-output pin for the simulation and Monte Carlo engines.

  python -m unittest tests.test_equivalence          # compare against tests/golden/baseline.npz
  python tests/test_equivalence.py --capture          # (re)write the golden file

Each case is a deterministic run (seeded RNG, serial MC).  The golden file was
captured from the code as it stood before the extensibility refactor, so this
test proves the refactor kept the physics and the numbers.
"""

import sys
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
GOLDEN = REPO / 'tests' / 'golden' / 'baseline.npz'

from spacecraft_ngc.physics.attitude import SpacecraftProperties
from spacecraft_ngc.physics.magnetorquer import MagnetorquerAssembly, TorqueRod, default_rods
from spacecraft_ngc.physics.orbit import OrbitalElements
from spacecraft_ngc.simulation import SimConfig, run_simulation
from spacecraft_ngc.analysis import monte_carlo as mc_module
from spacecraft_ngc.analysis.monte_carlo import MonteCarlo, run_campaign
from spacecraft_ngc.control.laws import FreeTumble, BdotDetumble, PDPointing
from spacecraft_ngc.utils.quaternions import euler_to_quat

ARRAYS = ['t', 'r_eci', 'v_eci', 'q_hist', 'omega_hist', 'B_body_hist',
          'm_cmd_hist', 'tau_hist', 'angle_error_hist', 'power_hist', 'eclipse_hist']


def _rods(extra=False):
    asm = MagnetorquerAssembly(default_rods())
    if extra:
        asm.add_rod(TorqueRod(location='-Y face', axis_body=np.array([0., -1., 0.]), m_max=0.35))
    return asm


def _cfg(control, extra_rods=False, **kw):
    base = dict(magnetorquers=_rods(extra_rods), control=control, duration_s=600.0, dt_out=10.0)
    base.update(kw)
    return SimConfig(**base)


Q_OFF = euler_to_quat(np.radians(30), np.radians(20), np.radians(10))
SLOW = np.array([0.002, -0.001, 0.001])

CASES = {
    'bdot_default':  lambda: (_cfg(BdotDetumble(), duration_s=600.0, dt_out=5.0), 1),
    'pd_quest':      lambda: (_cfg(PDPointing(), q0=Q_OFF, omega0=SLOW, duration_s=900.0), 2),
    'pd_triad':      lambda: (_cfg(PDPointing(), q0=Q_OFF, omega0=SLOW, duration_s=900.0,
                                   attitude_det_method='triad'), 3),
    'none':          lambda: (_cfg(FreeTumble(), duration_s=300.0, dt_out=5.0), 4),
    'bdot_4rods':    lambda: (_cfg(BdotDetumble(), extra_rods=True), 5),
    'pd_4rods':      lambda: (_cfg(PDPointing(), extra_rods=True, q0=Q_OFF, omega0=SLOW), 6),
    'bdot_custom':   lambda: (_cfg(BdotDetumble(gain=2e4, settle_threshold=0.05),
                                   spacecraft=SpacecraftProperties(mass_kg=12.0, length_x=0.3),
                                   orbital_elements=OrbitalElements(sma_km=6900, inc_deg=97.5,
                                                                   raan_deg=40, nu_deg=120),
                                   solar_panel_normals=[np.array([1., 0., 0.])],
                                   mag_noise_nT=200.0, sun_noise_deg=2.0), 7),
}


def run_case(name):
    cfg, seed = CASES[name]()
    r = run_simulation(cfg, rng=np.random.default_rng(seed))
    out = {f'{name}.{k}': np.asarray(getattr(r, k)) for k in ARRAYS}
    out[f'{name}.settling_time_s'] = np.array(np.nan if r.settling_time_s is None else r.settling_time_s)
    return out


def run_mc():
    """Serial, seeded MC: same draws in the same order on every run."""
    real = np.random.default_rng
    mc_module.np.random.default_rng = lambda seed=None: real(1234 if seed is None else seed)
    try:
        cfg = _cfg(BdotDetumble(), duration_s=300.0)
        mc = run_campaign(cfg, MonteCarlo(n_runs=3, max_workers=1))
    finally:
        mc_module.np.random.default_rng = real
    out = {}
    s = mc.summary()
    for k in ('convergence_rate_pct', 'rms_omega_mean', 'max_angle_mean_deg', 'mean_power_mean'):
        out[f'mc.summary.{k}'] = np.array(s[k])
    for key in ('angle_error', 'omega', 'power'):
        for part, arr in zip(('t', 'lo', 'med', 'hi'), mc.percentile_band(key)):
            out[f'mc.band.{key}.{part}'] = arr
    for i, r in enumerate(mc.runs):
        out[f'mc.run{i}.omega_hist'] = r.omega_hist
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
