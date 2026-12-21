"""
Every registered control law, analysis and quiz must point at content that exists,
so adding a law or topic can't silently leave the Learn panel blank.

  python -m unittest tests.test_registries
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from spacecraft_ngc.analysis import ANALYSES
from spacecraft_ngc.control.attitude_determination import ESTIMATORS
from spacecraft_ngc.control.laws import CONTROL_LAWS
from spacecraft_ngc.education.content import TOPICS
from spacecraft_ngc.education.quizzes import QUIZZES
from spacecraft_ngc.params import tunable_fields
from spacecraft_ngc.simulation import SimConfig


class Registries(unittest.TestCase):
    def test_control_laws_have_unique_keys_and_topics(self):
        keys = [law.key for law in CONTROL_LAWS]
        self.assertEqual(len(keys), len(set(keys)))
        for law in CONTROL_LAWS:
            self.assertIn(law.topic, TOPICS, law.__name__)

    def test_analyses_have_topics(self):
        cfg = SimConfig()
        for cls in ANALYSES:
            self.assertIn(cls().topic(cfg), TOPICS, cls.__name__)

    def test_default_estimator_registered(self):
        self.assertIn(SimConfig().attitude_det_method, ESTIMATORS)

    def test_every_param_has_a_label(self):
        for cls in (*CONTROL_LAWS, *ANALYSES):
            for f in tunable_fields(cls):
                self.assertTrue(f.metadata['label'], f'{cls.__name__}.{f.name}')

    def test_quizzes_belong_to_topics_and_answers_exist(self):
        for topic, questions in QUIZZES.items():
            self.assertIn(topic, TOPICS)
            for q in questions:
                self.assertIn(q['answer'], range(len(q['options'])), q['text'][:40])


if __name__ == '__main__':
    unittest.main()
