import unittest
from unittest.mock import patch

from src.web.__main__ import Pairing


class PairingTests(unittest.TestCase):
    def test_code_must_match_including_leading_zeroes(self):
        pairing = Pairing()
        pairing.pin = "001234"
        self.assertFalse(pairing.accept("1234"))
        self.assertTrue(pairing.accept("001234"))

    @patch("src.web.__main__.monotonic")
    def test_attempt_limit_expires(self, clock):
        clock.return_value = 0
        pairing = Pairing()
        for _ in range(5):
            self.assertFalse(pairing.accept(""))
        self.assertFalse(pairing.accept(pairing.pin))
        clock.return_value = 61
        self.assertTrue(pairing.accept(pairing.pin))
