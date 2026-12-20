"""Local phone dashboard. Run with python -m src.web."""
import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import ipaddress
import os
import shutil
import subprocess
import webbrowser
from pathlib import Path
import secrets
import socket
from threading import Event, Lock, Thread
from time import monotonic, sleep

import cv2
import drive
from simulator import Camera, Car, Controller, FPS, SUBSTEPS, TRACKS, Track, annotate


class Race:
    def __init__(self, physical):
        self.physical = physical
        self.lock = Lock()
        self.stop = Event()
        self.closing = False
        self.run = None
        self.reason = ""
        self.last_image = 0
        self.data = dict(mode="Physical car" if physical else "Simulation", phase="Connecting",
                         elapsed=0, wheel=50, speed=0, laps=None, image="", limit=1 if physical else 60)
        self.frames = None
        if physical:
            self.frames = drive.LiveFrames()
            self.frames.start()
            Thread(target=self.preview, daemon=True).start()
        else:
            self.track = Track(*TRACKS["practice"])
            self.camera = Camera(self.track)
            self.publish(self.camera.render(self.new_car()), [], 50, 0, 0, "Ready", 0)

    def new_car(self):
        return Car(self.track.straight / 2, -self.track.radius, 0)

    def preview(self):
        while not self.frames.stop.wait(.1):
            with self.lock:
                if self.run:
                    continue
                latest = self.frames.latest
                if self.frames.error or not latest or drive.perf_counter() - latest[0] > drive.MAX_FRAME_AGE:
                    self.data.update(image="", phase="Camera unavailable")
                else:
                    self.data.update(image=encode(latest[1]), phase="Ready")

    def publish(self, frame, path, wheel, speed, elapsed, phase, laps=None):
        display = frame.copy()
        if phase != "Ready":
            annotate(display, path, wheel, speed)
        image = encode(display)
        with self.lock:
            self.data.update(image=image, wheel=round(wheel), speed=round(speed),
                             elapsed=round(elapsed, 2), phase=phase, laps=laps)

    def observe(self, timestamp, frame, path, wheel, speed, elapsed, phase):
        if timestamp - self.last_image >= .08:
            self.last_image = timestamp
            self.publish(frame, path, wheel, speed, elapsed, phase)

    def cancel(self, reason):
        with self.lock:
            if self.run:
                self.reason = reason
                self.stop.set()

    def cancelled(self):
        if monotonic() - self.beat > 1 and not self.stop.is_set():
            self.cancel("Phone connection lost")
        return self.stop.is_set()

    def action(self, action, owner, limit):
        with self.lock:
            if action == "/start":
                if self.closing or self.run or not self.data["image"] or not owner or limit not in (1, 5, 15, 30, 60):
                    raise ValueError
                self.run = owner
                self.beat = monotonic()
                self.reason = ""
                self.stop.clear()
                self.data.update(limit=limit, elapsed=0, phase="Starting", laps=None if self.physical else 0)
                self.worker = Thread(target=self.execute, args=(limit,), daemon=False)
                self.worker.start()
            elif self.run and (action == "/stop" or (action == "/leave" and self.run == owner)):
                self.reason = "Stopped by operator"
                self.stop.set()
            elif action == "/state" and self.run == owner and self.run:
                self.beat = monotonic()
            return dict(self.data, active=bool(self.run), reason=self.reason)

    def execute(self, limit):
        try:
            result = self.hardware(limit) if self.physical else self.simulate(limit)
        except Exception as error:
            result = f"Race error: {error}"
        with self.lock:
            self.reason = result if result.startswith("Race error") else self.reason or result
            if result.startswith("Time limit"):
                self.data["elapsed"] = limit
            self.data.update(phase="Finished", speed=0, wheel=50)
            self.run = None
            self.stop.clear()

    def hardware(self, limit):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(drive.COMMAND_PERIOD)
            try:
                return drive.follow_lane(sock, self.frames, limit, False,
                                         observe=self.observe, cancelled=self.cancelled)
            finally:
                failures = 0
                for _ in range(10):
                    try:
                        drive.send_command(sock)
                    except OSError:
                        failures += 1
                    sleep(drive.COMMAND_PERIOD)
                if failures:
                    raise OSError("Neutral command delivery uncertain. Check the car immediately.")

    def simulate(self, limit):
        car, controller = self.new_car(), Controller()
        track = self.track
        position, _ = track.coordinates(car.x, car.y)
        distance = 0
        start = monotonic()
        for i in range(limit * FPS):
            if self.cancelled():
                return "Stopped"
            frame = self.camera.render(car)
            path, wheel, speed = controller.update(frame)
            if not path:
                return "Lane lost"
            for _ in range(SUBSTEPS):
                car.step(wheel, speed, 1 / (FPS * SUBSTEPS))
                if track.clearance(car.x, car.y) < 0:
                    return "Left lane"
            current, _ = track.coordinates(car.x, car.y)
            distance += (current - position + track.length / 2) % track.length - track.length / 2
            position = current
            elapsed = (i + 1) / FPS
            self.publish(frame, path, wheel, speed, elapsed, "Racing", int(distance / track.length))
            self.stop.wait(max(0, start + elapsed - monotonic()))
        return "Time limit reached"


def encode(frame):
    if frame.shape[1] > 800:
        frame = cv2.resize(frame, (800, round(frame.shape[0] * 800 / frame.shape[1])))
    return base64.b64encode(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])[1]).decode()


class Pairing:
    def __init__(self):
        self.pin = f"{secrets.randbelow(1000000):06d}"
        self.lock = Lock()
        self.failures = []

    def accept(self, code):
        with self.lock:
            now = monotonic()
            self.failures = [t for t in self.failures if now - t < 60]
            if len(self.failures) >= 5:
                return False
            if code.isascii() and secrets.compare_digest(code, self.pin):
                return True
            self.failures.append(now)
            return False


def advertise(addresses, port, label):
    from zeroconf import ServiceInfo, Zeroconf, IPVersion
    kind = "_apexrc._tcp.local."
    info = ServiceInfo(kind, f"APEX-{label}.{kind}", port=port,
                       parsed_addresses=addresses, server=f"apex-{label}.local.")
    service = Zeroconf(ip_version=IPVersion.V4Only)
    try:
        service.register_service(info)
    except Exception:
        service.close()
        raise
    return service


def discover(sock, port, label):
    while True:
        try:
            packet, peer = sock.recvfrom(128)
            if packet == b"APEX-RC-FIND-1":
                sock.sendto(f"APEX-RC-1 {port}".encode(), peer)
            elif packet == b"APEX-RC-FIND-2":
                sock.sendto(f"APEX-RC-2 {port} APEX-{label}".encode(), peer)
        except ConnectionResetError:
            continue
        except OSError:
            return


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, content, mime):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def do_GET(self):
        if self.path != "/":
            return self.send_error(404)
        self.reply(Path(__file__).with_name("index.html").read_bytes(), "text/html; charset=utf-8")

    def do_POST(self):
        if self.path == "/pair":
            pairing = getattr(self.server, "pairing", None)
            if pairing and pairing.accept(self.headers.get("X-Pair-Code", "")):
                return self.reply(self.server.key.encode(), "text/plain")
            return self.send_error(403)
        if not secrets.compare_digest(self.headers.get("X-Key", ""), self.server.key):
            return self.send_error(403)
        if self.path not in ("/state", "/start", "/stop", "/leave"):
            return self.send_error(404)
        try:
            data = self.server.race.action(self.path, self.headers.get("X-Owner"),
                                           int(self.headers.get("X-Limit", "0")))
        except ValueError:
            return self.send_error(409)
        self.reply(json.dumps(data).encode(), "application/json")


def remote_endpoint():
    executable = shutil.which("tailscale") or str(
        Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Tailscale" / "tailscale.exe")
    try:
        result = subprocess.run([executable, "status", "--json"], capture_output=True,
                                timeout=8, check=True, encoding="utf-8")
        status = json.loads(result.stdout)
        if status.get("BackendState") != "Running":
            raise ValueError
        network = ipaddress.ip_network("100.64.0.0/10")
        address = next(ipaddress.ip_address(ip) for ip in status["Self"]["TailscaleIPs"]
                       if ipaddress.ip_address(ip) in network)
    except (OSError, subprocess.SubprocessError, ValueError, KeyError, TypeError, StopIteration) as error:
        raise ValueError("Install Tailscale, sign in and connect it on the laptop, then retry.") from error
    return str(address), f"{int(address) - int(network.network_address):07d}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--car", action="store_true", help="Enable real vehicle commands")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--remote", action="store_true", help="Listen only on the Tailscale address")
    parser.add_argument("--open-browser", action="store_true", help="Open the dashboard on this computer")
    args = parser.parse_args()
    if args.remote:
        if args.host != "127.0.0.1" or args.port != 8080:
            parser.error("Remote mode selects its own network and uses port 8080.")
        try:
            args.host, device = remote_endpoint()
        except ValueError as error:
            parser.error(str(error))
    with ThreadingHTTPServer((args.host, args.port), Handler) as server:
        server.key = secrets.token_urlsafe(18)
        race = server.race = Race(args.car)
        addresses = socket.gethostbyname_ex(socket.gethostname())[2] if args.host == "0.0.0.0" else [args.host]
        print(race.data["mode"], flush=True)
        service = None
        if args.remote:
            server.pairing = Pairing()
            print(f"Remote device number: {device}\nPairing code: {server.pairing.pin}", flush=True)
        if args.host == "0.0.0.0":
            server.pairing = Pairing()
            label = secrets.token_hex(3).upper()
            print(f"Dashboard: APEX-{label}", flush=True)
            print(f"Android pairing code: {server.pairing.pin}", flush=True)
            discovery = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                discovery.bind((args.host, 38080))
                Thread(target=discover, args=(discovery, server.server_port, label), daemon=True).start()
            except OSError as error:
                discovery.close()
                print(f"UDP discovery unavailable: {error}", flush=True)
            try:
                service = advertise(addresses, server.server_port, label)
            except Exception as error:
                print(f"mDNS unavailable: {error}", flush=True)
        if args.open_browser:
            host = "127.0.0.1" if args.host == "0.0.0.0" else args.host
            url = f"http://{host}:{server.server_port}/#{server.key}"
            print(f"Computer dashboard: {url}", flush=True)
            Thread(target=webbrowser.open_new_tab, args=(url,), daemon=True).start()
        if not args.remote and (not args.open_browser or args.host == "0.0.0.0"):
            for ip in addresses:
                print(f"http://{ip}:{server.server_port}/#{server.key}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            with race.lock:
                race.closing = True
            race.cancel("Server shutting down")
            if race.frames:
                race.frames.stop.set()
        finally:
            if service:
                service.close()


if __name__ == "__main__":
    main()
