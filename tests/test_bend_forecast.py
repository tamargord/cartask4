import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
from bend_forecast import forecast, samples


class BendTests(unittest.TestCase):
    def test_unknown_approach(self):
        bank = np.zeros((12,4))
        labels = np.full(12,.1)
        self.assertTrue(np.isnan(forecast(bank,labels,np.ones(4))))
        self.assertAlmostEqual(forecast(bank,labels,np.zeros(4)),.1)

    def test_future_only_affects_label(self):
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            (folder/'config.json').write_text('{"mode":"physical"}')
            def example(last, speed):
                header = 'time,wheel,estimated_clearance_m,target_x,speed\n'
                rows = [f'{i/10},0,{.3 if i<25 else last},-.2,{speed if i==15 else 22}\n'
                        for i in range(31)]
                (folder/'commands.csv').write_text(header+''.join(rows))
                return samples(folder)
            a,y,_ = example(.2,22)
            b,z,_ = example(.1,22)
            np.testing.assert_equal(a,b)
            self.assertTrue(np.all(y>z))
            with self.assertRaises(ValueError):
                example(.1,0)
