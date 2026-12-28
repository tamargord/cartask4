import unittest
from subprocess import CompletedProcess
from unittest.mock import patch
import car_wifi as wifi


class WifiTests(unittest.TestCase):
    def test_already_connected(self):
        with patch.object(wifi, 'wlan', return_value=CompletedProcess([],0,' SSID : '+wifi.SSID)) as run:
            wifi.ensure_car_wifi()
            run.assert_called_once_with('show','interfaces')

    @patch('car_wifi.time.sleep')
    def test_switch_and_verify(self, sleep):
        other = CompletedProcess([],0,'SSID : '+wifi.SSID+'2\nBSSID : '+wifi.SSID)
        car = CompletedProcess([],0,'SSID : '+wifi.SSID)
        with patch.object(wifi,'wlan',side_effect=[other,other,other,car,car]) as run:
            wifi.ensure_car_wifi()
            self.assertEqual(run.call_args_list[1].args,('connect','name='+wifi.SSID,'ssid='+wifi.SSID))

    @patch('car_wifi.time.sleep')
    def test_unavailable(self, sleep):
        with patch.object(wifi,'wlan',return_value=CompletedProcess([],0,'Disconnected')):
            with self.assertRaises(RuntimeError):
                wifi.ensure_car_wifi()
