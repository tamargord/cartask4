"""Manual RC demonstration recorder for Windows."""
import csv
import argparse
from contextlib import nullcontext
import ctypes as ct
from ctypes import wintypes as wt
from datetime import datetime
from pathlib import Path
import socket
from threading import Thread, Event
from time import perf_counter, sleep

import cv2
from drive import (LiveFrames, send_command, COMMAND_PERIOD, MAX_FRAME_AGE,
                   FORWARD_OFFSET, NEUTRAL, _lane_with_corner, road_steering,
                   ANALYSIS_WIDTH)



def controls(keys):
    forward = 'W' in keys or 'UP' in keys
    reverse = 'S' in keys or 'DOWN' in keys
    if 'SPACE' in keys or forward == reverse:
        return NEUTRAL, NEUTRAL
    turn = int('D' in keys or 'RIGHT' in keys) - int('A' in keys or 'LEFT' in keys)
    return NEUTRAL + 64 * turn, NEUTRAL + (FORWARD_OFFSET if forward else -FORWARD_OFFSET)


def main(record=True):
    TITLE = "APEX - Teach a lap" if record else "APEX - Manual driving"
    ui = ct.windll.user32
    ui.GetForegroundWindow.restype = wt.HWND
    ui.FindWindowW.argtypes = (wt.LPCWSTR, wt.LPCWSTR)
    ui.FindWindowW.restype = wt.HWND
    codes = {k: ord(k) for k in 'WASD'}
    codes.update(LEFT=37, UP=38, RIGHT=39, DOWN=40, SPACE=32)
    folder = Path('output') / datetime.now().strftime('lesson-%Y%m%d-%H%M%S')
    if record:
        folder.mkdir(parents=True)
    frames = LiveFrames()
    frames.start()
    closed = Event()
    heartbeat = 0
    actual = (128, 128)
    armed = False
    cv2.namedWindow(TITLE, cv2.WINDOW_AUTOSIZE)
    window = ui.FindWindowW(None, TITLE)
    if not window:
        raise RuntimeError('Cannot identify preview window')
    ui.SetForegroundWindow(window)

    def transmit():
        nonlocal actual, armed
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(COMMAND_PERIOD)
            try:
                while not closed.is_set():
                    now = perf_counter()
                    latest = frames.latest
                    valid = (ui.GetForegroundWindow() == window and latest is not None
                             and now - latest[0] < MAX_FRAME_AGE and now - heartbeat < .2)
                    keys = {k for k, code in codes.items() if ui.GetAsyncKeyState(code) & 0x8000}
                    if not valid or 'SPACE' in keys:
                        armed = False
                    elif not keys:
                        armed = True
                    actual = controls(keys) if armed else (128, 128)
                    send_command(sock, *actual)
                    closed.wait(COMMAND_PERIOD)
            finally:
                closed.set()
                for _ in range(10):
                    send_command(sock)
                    sleep(COMMAND_PERIOD)

    motor = Thread(target=transmit)
    writer = cv2.VideoWriter(str(folder / 'camera.avi'), cv2.VideoWriter_fourcc(*'MJPG'), 30, (640, 360)) if record else None
    if record and not writer.isOpened():
        raise RuntimeError('Cannot record camera')
    start = perf_counter()
    last = None
    lane = []
    motor.start()
    try:
        with ((folder / 'commands.csv').open('w', newline='', buffering=1) if record else nullcontext()) as log:
            if record:
                rows = csv.writer(log)
                rows.writerow(['frame','seconds','steering','throttle','auto_wheel_percent','lane_points'])
            index = 0
            while not closed.is_set():
                latest = frames.latest
                if frames.error or perf_counter() - (latest[0] if latest else start) > (3 if latest else 10):
                    if record:
                        if frames.error:
                            raise frames.error
                        break
                    heartbeat = 0
                    frames.stop.set()
                    if frames.is_alive():
                        frames.join(.05)
                    else:
                        frames = LiveFrames()
                        frames.start()
                        start = perf_counter()
                    latest = None
                if latest is None and not record:
                    import numpy as np
                    screen = np.zeros((466, 640, 3), dtype=np.uint8)
                    cv2.putText(screen, 'Stopped - connecting to camera', (32, 230), 0, .9, (90,220,255), 2)
                    cv2.imshow(TITLE, screen)
                    sleep(.04)
                if latest and latest is not last:
                    last = latest
                    t, frame = latest
                    steer, throttle = actual
                    if record:
                        _, lane, corner = _lane_with_corner(frame, lane)
                        auto = corner if corner is not None else (round(road_steering(lane, ANALYSIS_WIDTH), 1) if lane else '')
                    image = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
                    if record:
                        writer.write(image)
                        rows.writerow([index, round(t-start, 4), steer, throttle, auto, len(lane)])
                        index += 1
                    screen = cv2.copyMakeBorder(image, 42, 64, 0, 0, cv2.BORDER_CONSTANT, value=(32,25,21))
                    status = 'STOP' if throttle == 128 else ('FORWARD' if throttle > 128 else 'REVERSE')
                    status += {64:' LEFT',192:' RIGHT',128:''}[steer]
                    if ui.GetForegroundWindow() != window:
                        status = 'Click here to enable keys'
                    elif ui.GetAsyncKeyState(32) & 0x8000:
                        status = 'BRAKE'
                    elif not armed:
                        status = 'Release all driving keys'
                    elif throttle == 128:
                        status = 'READY - hold W or Up'
                    for y, msg, color in [(28, f'REC  {int(t-start)}s    {status}' if record else f'NOT RECORDING    {status}', (90,220,255)),
                            (429, 'Hold W/S to drive + A/D to steer   |   Arrows also work', (245,245,245)),
                            (454, 'Release to stop   |   Space: brake   |   Q or Esc: exit', (210,210,210))]:
                        cv2.putText(screen, msg, (12,y), 0, .55, color, 1, cv2.LINE_AA)
                    cv2.imshow(TITLE, screen)
                    heartbeat = perf_counter()
                if cv2.waitKey(5) & 255 in (27, 81, 113) or cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        closed.set()
        frames.stop.set()
        motor.join()
        if record:
            writer.release()
        cv2.destroyAllWindows()
        frames.join()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-record", action="store_true")
    main(not parser.parse_args().no_record)
