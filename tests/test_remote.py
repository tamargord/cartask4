import json
import unittest
from unittest.mock import patch

from src.web.__main__ import remote_endpoint


class RemoteTests(unittest.TestCase):
    @patch("src.web.__main__.subprocess.run")
    def test_device_number(self, run):
        for host, number in [("100.64.0.1", "0000001"), ("100.100.1.2", "2359554"),
                             ("100.127.255.255", "4194303")]:
            run.return_value.stdout = json.dumps({
                "BackendState": "Running", "Self": {"TailscaleIPs": ["fd00::1", host]}})
            self.assertEqual(remote_endpoint(), (host, number))

    @patch("src.web.__main__.subprocess.run")
    def test_no_fallback_to_lan(self, run):
        for state, host in [("Stopped", "100.64.0.1"), ("Running", "192.168.1.2")]:
            run.return_value.stdout = json.dumps({
                "BackendState": state, "Self": {"TailscaleIPs": [host]}})
            with self.assertRaises(ValueError):
                remote_endpoint()

    @patch("src.web.__main__.subprocess.run", side_effect=FileNotFoundError)
    def test_missing_client(self, run):
        with self.assertRaisesRegex(ValueError, "Install Tailscale"):
            remote_endpoint()
