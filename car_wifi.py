"""Windows preflight for the saved RC car WLAN profile."""
import re
import subprocess
import time

SSID = 'WL_FPV_CAR_98889910'


def wlan(*args):
    try:
        return subprocess.run(['netsh', 'wlan', *args], capture_output=True,
                              text=True, errors='replace', timeout=5)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f'Windows Wi-Fi check failed: {exc}') from exc


def connected():
    result = wlan('show', 'interfaces')
    if result.returncode:
        raise RuntimeError('Cannot check Wi-Fi: ' + (result.stderr or result.stdout).strip())
    return any(re.fullmatch(r'\s*SSID\s*:\s*' + SSID + r'\s*', line)
               for line in result.stdout.splitlines())


def ensure_car_wifi():
    if connected():
        return
    print(f'Connecting to {SSID}...', flush=True)
    for _ in range(3):
        result = wlan('connect', f'name={SSID}', f'ssid={SSID}')
        for _ in range(8):
            time.sleep(.5)
            if connected():
                # Allow Windows to obtain an address before opening RTSP.
                time.sleep(2)
                if connected():
                    return
    detail = (result.stderr or result.stdout).strip() if result.returncode else ''
    raise RuntimeError(f'Could not join {SSID}. Check car power and the saved Wi-Fi profile. {detail}')
