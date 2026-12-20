import unittest

import cv2
import numpy as np

from drive import find_drawn_lane, road_steering


class DrawnRoadTests(unittest.TestCase):
    def test_stop_without_markings_or_center_dashes(self):
        frame = np.full((238, 424, 3), 180, np.uint8)
        self.assertFalse(find_drawn_lane(frame)[1])
        cv2.line(frame, (55, 237), (140, 167), (0, 0, 0), 6)
        cv2.line(frame, (290, 237), (416, 167), (0, 0, 0), 6)
        self.assertFalse(find_drawn_lane(frame)[1])

    def test_follow_bend_and_recenter(self):
        bend = [(161, 236), (181, 228), (197, 221), (215, 214),
                (226, 208), (259, 205), (287, 202), (319, 198)]
        self.assertGreater(road_steering(bend, 424), 80)
        self.assertLess(road_steering([(424-x, y) for x, y in bend], 424), 20)
        exit_path = [(155, 228), (166, 221), (177, 214), (187, 207),
                     (198, 200), (208, 193), (218, 186), (230, 178)]
        self.assertLess(road_steering(exit_path, 424), 50)
