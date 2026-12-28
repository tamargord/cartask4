import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from track_memory import TrackMemory


class MemoryTests(unittest.TestCase):
    def test_reload_and_use_only_moving_examples(self):
        with TemporaryDirectory() as tmp:
            np.savez(Path(tmp)/'road_geometry.npz', bank=[], targets=[])
            memory = TrackMemory(tmp, tmp)
            frame = np.full((180, 320, 3), 200, np.uint8)
            frame[:, 100:104] = 0
            for i in range(40):
                memory.record(i/20, frame, [], 30, 40 if i < 25 else 0, i/20, '')
            memory.save()
            with patch('track_memory.dashes', return_value=np.array([130, 120])), \
                    patch('road_assist.RoadAssist.predict', side_effect=lambda f,p,w: w):
                loaded = TrackMemory(tmp, tmp)
                self.assertTrue(5 <= loaded.examples <= 7)
                self.assertEqual(loaded.predict(frame, [], 30), 16)
                self.assertEqual(loaded.predict(frame, [], 70), 70)
                self.assertEqual(loaded.predict(frame*0, [], 30), 30)

    def test_sweeping_bend_with_clipped_bottom_stripe(self):
        from road_assist import RoadAssist
        ink = np.zeros((360, 640), dtype=bool)
        for i, y in enumerate(range(336, 281, -6)):
            left, right = 188 + i*24, 637 - i*5
            ink[y, left-3:left+4] = True
            ink[y, right-3:right+4] = True
        path = RoadAssist.sweeping_bend(ink, (255, 261), ink.shape)
        self.assertEqual(len(path), 9)
        self.assertEqual(path[0][1], 330)
        ink[312, 550:] = False
        self.assertFalse(RoadAssist.sweeping_bend(ink, (255, 261), ink.shape))
