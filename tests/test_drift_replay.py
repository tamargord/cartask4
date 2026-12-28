import unittest
from unittest.mock import patch
import numpy as np
from drift_replay import approach, fit


class DriftReplayTests(unittest.TestCase):
    def test_only_closing_gap_on_hard_left(self):
        rows = np.array([[3,-2,0,-4],[3,2,0,-4],[3,-2,2,-4],[3,-2,0,2]])
        np.testing.assert_allclose(approach(rows), [.08,0,0,0])

    def test_learn_from_multiple_drives(self):
        data = np.array([[3,-2,0,-4]])
        with patch('drift_replay.samples',return_value=(data,np.array([.11]),None)):
            self.assertAlmostEqual(fit(['a','b']),.5)
        with patch('drift_replay.samples',return_value=(data*0,np.array([0]),None)):
            with self.assertRaises(ValueError):
                fit(['a'])


    def test_score_before_learning_and_exclude_future(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from drift_replay import learn_after_drive
        with TemporaryDirectory() as root:
            for name in ('01','02','03'):
                folder = Path(root)/name
                folder.mkdir()
                (folder/'config.json').write_text('{"mode":"physical"}')
                (folder/'summary.json').write_text('{}')
            def run(path, horizon):
                loss = .04 if path.name=='01' else .08
                return np.array([[3,-2,0,-4]]),np.array([.15-loss]),np.array([1.])
            with patch('drift_replay.samples',side_effect=run):
                report = learn_after_drive(Path(root)/'02')
            self.assertEqual(report['training_runs'],['01','02'])
            self.assertAlmostEqual(report['next_factor'],.75)
            self.assertAlmostEqual(report['scores'][0]['forecast_mae_m'],.04)
