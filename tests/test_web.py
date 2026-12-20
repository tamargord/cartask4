"""Dashboard checks with no real camera or UDP traffic."""
import unittest
from unittest.mock import patch, Mock
from time import monotonic

from src.web.__main__ import Race


class DashboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.race = Race(False)

    def test_disconnect(self):
        race = self.race
        race.action("/start", "phone", 5)
        race.action("/state", "observer", 0)
        race.worker.join(2)
        self.assertIsNone(race.run)
        self.assertEqual(race.reason, "Phone connection lost")
        self.assertEqual(race.data["speed"], 0)

    def test_stop(self):
        race = self.race
        with self.assertRaises(ValueError):
            race.action("/start", "phone", 61)
        race.action("/start", "phone", 5)
        with self.assertRaises(ValueError):
            race.action("/start", "another", 5)
        race.action("/stop", "another", 0)
        race.worker.join(2)
        self.assertIsNone(race.run)
        self.assertEqual(race.reason, "Stopped by operator")

    @patch("src.web.__main__.socket.socket")
    def test_camera_error_requests_neutral(self, socket):
        race = Race(False)
        race.frames = Mock(error=ValueError("Camera failure"))
        race.beat = monotonic()
        with self.assertRaisesRegex(ValueError, "Camera failure"):
            race.hardware(1)
        calls = socket.return_value.__enter__.return_value.sendto.call_args_list
        self.assertEqual(len(calls), 10)
        self.assertTrue(all(call.args[0][9:11] == bytes([128, 128]) for call in calls))
