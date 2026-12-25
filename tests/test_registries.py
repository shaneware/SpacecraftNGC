"""
Every registered control law, estimator, sensor, analysis, scenario and quiz must
point at content that exists, so adding one can't silently leave the Learn panel
blank, and every catalog product a model names must have a datasheet entry.

  python -m unittest tests.test_registries
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import json

from spacecraft_ngc.analysis import ANALYSES
from spacecraft_ngc.catalog import DATASHEETS
from spacecraft_ngc.control.attitude_determination import ATTITUDE_METHODS
from spacecraft_ngc.control.laws import CONTROL_LAWS
from spacecraft_ngc.education.content import TOPICS
from spacecraft_ngc.education.quizzes import QUIZZES
from spacecraft_ngc.estimation import ESTIMATORS, RateFromGyro
from spacecraft_ngc.fidelity import FIDELITIES
from spacecraft_ngc.params import tunable_fields
from spacecraft_ngc.physics.reaction_wheel import default_wheels
from spacecraft_ngc.scenarios import SCENARIOS, Scenario
from spacecraft_ngc.sensors import SENSOR_TYPES, default_sensors
from spacecraft_ngc.simulation import SimConfig


class Registries(unittest.TestCase):
    def test_control_laws_have_unique_keys_and_topics(self):
        keys = [law.key for law in CONTROL_LAWS]
        self.assertEqual(len(keys), len(set(keys)))
        for law in CONTROL_LAWS:
            self.assertIn(law.topic, TOPICS, law.__name__)

    def test_analyses_have_topics_and_groups(self):
        from spacecraft_ngc.analysis.base import ANALYSIS_GROUPS
        cfg = SimConfig()
        for cls in ANALYSES:
            self.assertIn(cls().topic(cfg), TOPICS, cls.__name__)
            self.assertIn(cls.group, ANALYSIS_GROUPS, cls.__name__)

    def test_faults_have_topics(self):
        from spacecraft_ngc.faults import FAULT_TYPES
        for cls in FAULT_TYPES:
            self.assertIn(cls.topic, TOPICS, cls.__name__)
        for key in ('fault_signatures', 'trending', 'anomaly_resolution', 'lifetime'):
            self.assertIn(key, QUIZZES)

    def test_estimators_and_sensors_have_topics(self):
        for cls in (*ESTIMATORS, *SENSOR_TYPES):
            self.assertIn(cls.topic, TOPICS, cls.__name__)
        self.assertIn(RateFromGyro().vector_method, ATTITUDE_METHODS)
        self.assertIn('simulation_fidelity', TOPICS)

    def test_disturbances_and_phase_topics_exist(self):
        from spacecraft_ngc.physics.disturbances import DISTURBANCES
        for d in DISTURBANCES:
            self.assertIn(d.topic, TOPICS, d.key)
        for key in ('mission_requirements', 'geomagnetic_field', 'flight_software_interface',
                    'sun_safe', 'guidance', 'modes', 'fdir', 'operations'):
            self.assertIn(key, TOPICS)
            self.assertIn(key, QUIZZES)

    def test_default_hardware_names_catalog_products(self):
        for s in default_sensors():
            self.assertEqual(DATASHEETS[s.product].kind, s.kind, s.name)
        for w in default_wheels():
            self.assertEqual(DATASHEETS[w.product].kind, 'wheel')

    def test_every_datasheet_value_cites_a_source(self):
        for ds in DATASHEETS.values():
            for key, spec in ds.specs.items():
                self.assertTrue(spec.source and spec.unit, f'{ds.product}.{key}')

    def test_scenarios_round_trip_through_json_and_build(self):
        base = SimConfig()
        for name, scn in SCENARIOS.items():
            self.assertEqual(Scenario.from_dict(json.loads(json.dumps(scn.to_dict()))), scn)
            self.assertIn(scn.fidelity, FIDELITIES)
            scn.to_config(base)

    def test_scenario_rejects_unknown_fields(self):
        d = next(iter(SCENARIOS.values())).to_dict()
        with self.assertRaises(ValueError):
            Scenario.from_dict({**d, 'contorl': 'bdot'})
        with self.assertRaises(ValueError):
            Scenario.from_dict({**d, 'control_params': {'gian': 1.0}})

    def test_every_param_has_a_label(self):
        for cls in (*CONTROL_LAWS, *ANALYSES, *ESTIMATORS, *SENSOR_TYPES):
            for f in tunable_fields(cls):
                self.assertTrue(f.metadata['label'], f'{cls.__name__}.{f.name}')

    def test_quizzes_belong_to_topics_and_answers_exist(self):
        for topic, questions in QUIZZES.items():
            self.assertIn(topic, TOPICS)
            for q in questions:
                self.assertIn(q['answer'], range(len(q['options'])), q['text'][:40])


if __name__ == '__main__':
    unittest.main()
