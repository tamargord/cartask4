"""Local keyboard controller for the physical car."""
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
import secrets
import socket
from threading import Thread, Lock, Event
from time import perf_counter, sleep
import webbrowser
import sys

lesson = None

import drive
from teach import controls
from src.web.__main__ import Handler, encode


class Controller:
    def __init__(self):
        self.lock = Lock()
        self.reset()

    def reset(self, reason=""):
        self.reason = reason
        self.token = secrets.token_hex(16)
        self.armed = False
        self.seq = 0
        self.keys = set()

    def check(self, now, live):
        if self.armed and (not live or now >= self.deadline):
            self.reset("Camera feed interrupted" if not live else "Keyboard updates timed out")
        return controls(self.keys)

    def update(self, data, now, live):
        self.check(now, live)
        if data.get("token") != self.token:
            return False
        if data.get("stop"):
            self.reset()
            return False
        seq = data["seq"]
        if live and type(seq) is int and seq > self.seq:
            if not self.armed and data.get("arm") and not data["keys"]:
                self.reason = ""
                self.token = secrets.token_hex(16)
                self.armed = True
            if self.armed:
                self.keys = set(data["keys"])
                self.seq = seq
                self.deadline = now + .25
        return self.armed


def live():
    frame = frames.latest
    return frame is not None and not frames.error and perf_counter() - frame[0] < drive.MAX_FRAME_AGE


def transmit():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(drive.COMMAND_PERIOD)
        try:
            while not done.is_set():
                with controller.lock:
                    command = controller.check(perf_counter(), live())
                    drive.send_command(sock, *command)
                    if lesson:
                        lesson.sample(frames.latest, command, controller.armed)
                done.wait(drive.COMMAND_PERIOD)
        finally:
            done.set()
            for _ in range(10):
                try:
                    drive.send_command(sock)
                except OSError:
                    print("Unable to send stop command")
                sleep(drive.COMMAND_PERIOD)


class KeyboardServer(ThreadingHTTPServer):
    allow_reuse_address = False

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class KeyboardHandler(Handler):
    protocol_version = "HTTP/1.1"
    timeout = 5

    def do_GET(self):
        if self.path != "/":
            return self.send_error(404)
        self.reply(Path(__file__).with_name("keyboard.html").read_bytes(), "text/html; charset=utf-8")

    def do_POST(self):
        if self.path != "/input":
            return self.send_error(404)
        if not self.headers.get("X-Key"):
            return self.send_error(401)
        if not secrets.compare_digest(self.headers.get("X-Key", ""), self.server.key):
            return self.send_error(403)
        try:
            size = int(self.headers["Content-Length"])
            if not 0 < size <= 1024:
                raise ValueError
            data = json.loads(self.rfile.read(size))
            with controller.lock:
                ready = live() and not done.is_set()
                armed = controller.update(data, perf_counter(), ready)
                token = None if controller.armed and not armed else controller.token
                reason = controller.reason
        except (AttributeError, ValueError, TypeError, KeyError):
            return self.send_error(400)
        image = encode(frames.latest[1]) if ready else ""
        self.reply(json.dumps(dict(token=token, armed=armed, image=image, reason=reason,
                                   recording=lesson.status if lesson else "")).encode(), "application/json")


def reconnect_camera():
    global frames
    while not done.wait(1):
        if not frames.is_alive():
            frames = drive.LiveFrames()
            frames.start()


if __name__ == "__main__":
    with KeyboardServer(("127.0.0.1", 8091), KeyboardHandler) as server:
        continuous = "--continuous-lesson" in sys.argv
        if "--lesson" in sys.argv or continuous:
            from lesson import Lesson
            lesson = Lesson(continuous=True) if continuous else Lesson()
        server.key = secrets.token_hex(24)
        controller = Controller()
        done = Event()
        frames = drive.LiveFrames()
        frames.start()
        Thread(target=reconnect_camera, daemon=True).start()
        motor = Thread(target=transmit)
        motor.start()
        try:
            url = f"http://127.0.0.1:8091/#{server.key}"
            print("APEX keyboard driving. Press Ctrl+C to exit.", url, flush=True)
            webbrowser.open(url)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            done.set()
            motor.join()
            frames.stop.set()
