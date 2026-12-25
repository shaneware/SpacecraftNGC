"""
Reference mission, requirements and the verification matrix.

  python -m unittest tests.test_verification

Runs only the fast checks; the mission checks (minutes) run from
python -m spacecraft_ngc.verification.
"""

import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from spacecraft_ngc.mission import REFERENCE_MISSION, REQUIREMENTS, REQUIREMENTS_BY_ID, sun_synchronous_inclination
from spacecraft_ngc.verification import CHECKS, FAST_CHECKS, markdown, run_matrix

METHODS = {'Analysis', 'Test', 'Inspection', 'Demonstration'}


class Requirements(unittest.TestCase):
    def test_ids_are_unique(self):
        self.assertEqual(len(REQUIREMENTS_BY_ID), len(REQUIREMENTS))

    def test_each_requirement_is_complete_and_traceable(self):
        for r in REQUIREMENTS:
            self.assertIn(r.method, METHODS, r.id)
            self.assertTrue(r.text.endswith('.') and r.rationale, r.id)
            self.assertIn(' shall ', f' {r.text} ', r.id)
            if r.parent:
                self.assertIn(r.parent, REQUIREMENTS_BY_ID, r.id)
            if r.check:
                self.assertIn(r.check, CHECKS, r.id)

    def test_every_check_verifies_a_requirement(self):
        self.assertEqual(set(CHECKS), {r.check for r in REQUIREMENTS if r.check})

    def test_reference_orbit_is_sun_synchronous_at_500_km(self):
        self.assertAlmostEqual(REFERENCE_MISSION.orbit.inc_deg, 97.40, delta=0.02)
        self.assertAlmostEqual(sun_synchronous_inclination(7078.137), 98.19, delta=0.05)   # 700 km


class FastChecks(unittest.TestCase):
    def test_fast_checks_pass(self):
        rows = run_matrix(fast=True, progress=lambda *_: None)
        ran = [row for row in rows if row.result is not None]
        self.assertEqual({row.requirement.check for row in ran}, set(FAST_CHECKS))
        for row in ran:
            self.assertTrue(row.result.passed, f'{row.requirement.id}: {row.result.measured}')
        table = markdown(rows)
        self.assertIn('| ADCS-009 |', table)
        self.assertIn('**Phase 8**', table)      # a requirement whose check a later phase brings (ADCS-010)
        self.assertIn('**not run**', table)      # a slow check skipped by --fast


if __name__ == '__main__':
    unittest.main()
