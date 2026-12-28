import unittest
from math import hypot
from pursuit import pursuit_target, pursuit_steering


class PursuitTests(unittest.TestCase):
    def test_shorter_radius_in_turn(self):
        straight = pursuit_target([(0, 1), (0, 3)])
        turn = pursuit_target([(0, 1), (2, 3)])
        self.assertAlmostEqual(hypot(*straight), 1.95)
        self.assertAlmostEqual(hypot(*turn), 1.4)
        self.assertAlmostEqual(turn[1]-turn[0], 1)

    def test_visible_limits(self):
        self.assertEqual(pursuit_target([(0, 1), (0, 1.2)]), (0, 1.2))
        self.assertEqual(pursuit_target([(0, 2), (0, 3)]), (0, 2))
        self.assertIsNone(pursuit_steering([], 640, 360))

    def test_scaled_and_mirrored(self):
        for sign in (-1, 1):
            path = [(320, 354), (320+sign*90, 290), (320+sign*110, 260)]
            wheel = pursuit_steering(path, 640, 360)
            self.assertGreater(sign*(wheel-50), 0)
            self.assertEqual(wheel, pursuit_steering([(x/2,y/2) for x,y in path], 320, 180))
            self.assertTrue(0 <= wheel <= 100)
