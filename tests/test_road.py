import unittest

import cv2
import numpy as np

from drive import clipped_lane, find_drawn_lane, road_steering


class DrawnRoadTests(unittest.TestCase):
    def test_straight_correction_overcomes_trim(self):
        for sign in (-1, 1):
            path = [(212 + sign * 10, y) for y in range(236, 170, -6)]
            self.assertGreater(sign * (road_steering(path, 424) - 50), 0)

    def test_clipped_bend_requires_both_edges_and_guide(self):
        image = np.full((360, 640, 3), 180, np.uint8)
        cv2.line(image, (400, 354), (250, 264), 0, 4)
        cv2.line(image, (0, 294), (12, 264), 0, 4)
        self.assertFalse(clipped_lane(image))
        for y in range(354, 263, -18):
            x = 215 - (354-y)//2
            cv2.line(image, (x, y), (x-3, y-6), 0, 4)
        for frame, sign in [(image, -1), (cv2.flip(image, 1), 1)]:
            path = clipped_lane(frame)
            self.assertTrue(path)
            self.assertGreater(sign * (road_steering(path, 640) - 50), 0)
        image[:, :60] = 180
        self.assertFalse(clipped_lane(image))

    def test_solid_path_without_center_marks(self):
        from road_assist import RoadAssist
        frame = np.full((180,320,3),180,np.uint8)
        cv2.line(frame,(43,179),(68,140),(85,30,15),3)
        self.assertFalse(RoadAssist.solid_path(frame))
        cv2.line(frame,(231,179),(209,140),(85,30,15),3)
        self.assertTrue(RoadAssist.solid_path(frame))
        cv2.line(frame,(165,179),(165,140),(85,30,15),3)
        self.assertFalse(RoadAssist.solid_path(frame))

    def test_edge_enters_from_bottom_corner(self):
        frame = np.full((238, 424, 3), 180, np.uint8)
        cv2.line(frame, (1, 237), (39, 178), 0, 3)
        cv2.line(frame, (258, 237), (165, 178), 0, 4)
        for image in (frame, cv2.flip(frame, 1)):
            self.assertTrue(find_drawn_lane(image)[1])
        frame[:, :60] = 180
        self.assertFalse(find_drawn_lane(frame)[1])

    def test_shadow_outside_turn(self):
        frame = np.full((238, 424, 3), 180, np.uint8)
        cv2.line(frame, (92, 237), (55, 178), 0, 5)
        cv2.line(frame, (251, 237), (222, 178), 0, 12)
        expected = find_drawn_lane(frame)[1]
        self.assertTrue(expected)
        cv2.line(frame, (362, 237), (282, 178), 0, 8)
        self.assertEqual(find_drawn_lane(frame)[1], expected)

    def test_anticipate_bend_from_straight(self):
        approach = [(187, 236), (195, 228), (202, 221), (209, 214),
                    (216, 207), (222, 200), (233, 193)]
        self.assertGreater(road_steering(approach, 424), 50)
        self.assertLess(road_steering([(424-x, y) for x, y in approach], 424), 50)
        straight = [(212, y) for _, y in approach]
        noisy = straight[:-1] + [(245, 193)]
        self.assertEqual(road_steering(straight, 424), road_steering(noisy, 424))

    def test_hairpin_with_shadow_at_border(self):
        frame = np.full((238, 424, 3), 180, np.uint8)
        # The left boundary touches a dark patch at the bottom of the image.
        cv2.rectangle(frame, (0, 202), (8, 237), 0, -1)
        cv2.line(frame, (0, 237), (50, 237), 0, 2)
        cv2.polylines(frame, [np.array([(45, 237), (95, 221), (150, 214),
                                        (206, 207), (248, 200)])], False, 0, 4)
        cv2.line(frame, (365, 237), (403, 201), 0, 5)
        for img, sign in [(frame, 1), (cv2.flip(frame, 1), -1)]:
            _, path = find_drawn_lane(img)
            self.assertTrue(path)
            self.assertGreater(sign * (road_steering(path, 424) - 50), 35)

    def test_two_solid_lines_without_dashes(self):
        frame = np.full((238, 424, 3), 180, np.uint8)
        self.assertFalse(find_drawn_lane(frame)[1])
        cv2.line(frame, (85, 237), (155, 167), (0, 0, 0), 5)
        self.assertFalse(find_drawn_lane(frame)[1])
        cv2.line(frame, (339, 237), (269, 167), (0, 0, 0), 5)
        _, path = find_drawn_lane(frame)
        self.assertGreaterEqual(len(path), 8)
        self.assertTrue(all(abs(x - 212) < 1 for x, _ in path))
        for y in (180, 200, 220):
            cv2.line(frame, (230, y), (230, y+7), (0, 0, 0), 3)
        self.assertEqual(find_drawn_lane(frame)[1], path)
        frame[:, 250:] = 180
        self.assertFalse(find_drawn_lane(frame, path)[1])

    def test_tight_corner_both_directions(self):
        frame = np.full((238, 424, 3), 180, np.uint8)
        cv2.line(frame, (20, 237), (135, 180), (0, 0, 0), 5)
        cv2.line(frame, (305, 237), (423, 196), (0, 0, 0), 5)
        for image, direction in [(frame, 1), (cv2.flip(frame, 1), -1)]:
            _, path = find_drawn_lane(image)
            self.assertTrue(path)
            self.assertGreater(direction * (road_steering(path, 424) - 50), 25)

    def test_follow_bend_and_recenter(self):
        bend = [(161, 236), (181, 228), (197, 221), (215, 214),
                (226, 208), (259, 205), (287, 202), (319, 198)]
        self.assertGreater(road_steering(bend, 424), 80)
        self.assertLess(road_steering([(424-x, y) for x, y in bend], 424), 20)
        exit_path = [(155, 228), (166, 221), (177, 214), (187, 207),
                     (198, 200), (208, 193), (218, 186), (230, 178)]
        self.assertLess(road_steering(exit_path, 424), 50)
