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
from time import monotonic

import cv2
import drive
import rc_race
from race_log import draw, draw_unverified_guide
import re
import zipfile
import tempfile
from simulator import Camera, Car, TRACKS, Track


class Race:
    def __init__(self, physical):
        self.physical = physical
        self.cfg = rc_race.settings(physical)
        self.layout = 'practice'
        self.lock = Lock()
        self.stop = Event()
        self.closing = False
        self.estop = False
        self.stop_pending = False
        self.stop_failed = False
        self.stop_status = ""
        self.run = None
        self.reason = ""
        self.last_image = 0
        self.data = dict(mode="Physical car" if physical else "Simulation", phase="Connecting",
                         elapsed=0, wheel=50, speed=0, laps=None, image="", limit=1 if physical else 60, alignment_ready=False, alignment_reason="waiting_for_frame")
        self.frames = None
        if physical:
            self.frames = drive.LiveFrames()
            self.frames.start()
            Thread(target=self.preview, daemon=True).start()
        else:
            self.track = Track(*TRACKS["practice"])
            self.camera = Camera(self.track, focal=175.)
            self.data.update(image=encode(self.camera.render(self.new_car())),phase="Ready",laps=0)

    def new_car(self):
        return Car(self.track.straight / 2, -self.track.radius, 0)

    def preview(self):
        pilot = None
        previous = None
        aligned_since = None
        while not self.frames.stop.wait(.04):
            with self.lock:
                if self.run:
                    pilot = None
                    previous = None
                    aligned_since = None
                    continue
                latest = self.frames.latest
                age = drive.perf_counter() - latest[0] if latest else float('inf')
                if self.frames.error or not latest or age > self.cfg.timeout:
                    pilot = None
                    previous = None
                    aligned_since = None
                    self.data.update(image="", phase="Camera unavailable",
                                     alignment_ready=False, alignment_reason="stale_camera")
                elif latest is not previous:
                    previous = latest
                    try:
                        if pilot is None or pilot.cfg != self.cfg:
                            pilot = rc_race.Pilot(self.cfg, rc_race.model_for(True))
                            aligned_since = None
                        cmd = pilot.update(latest[1],latest[0],age)
                        aligned, reason = rc_race.alignment_check(cmd,self.cfg)
                        if aligned:
                            if aligned_since is None:
                                aligned_since = latest[0]
                        else:
                            aligned_since = None
                        ready = aligned_since is not None and latest[0]-aligned_since>=.5
                        if aligned and not ready:
                            reason = 'checking_alignment'
                        # Preview computes commands but never transmits them.
                        pilot.previous = rc_race.Command()
                        frame = draw(latest[1],cmd,pilot.detector.ground,0,None,0,0,labels=False)
                        visible_guide = False
                        if cmd.lane is None:
                            frame, visible_guide = draw_unverified_guide(latest[1])
                        phase = ("Ready to drive" if ready else "Checking alignment" if aligned
                                 else "Reposition car" if cmd.lane else
                                 "Guide visible - verify both borders" if visible_guide else "Looking for road")
                        self.data.update(image=encode(frame),phase=phase,
                                         confidence=round(100*cmd.lane.confidence) if cmd.lane else 0,
                                         alignment_ready=ready,alignment_reason=reason,
                                         lateral_scale=pilot.detector.lateral_scale,fps=0)
                    except (ValueError, cv2.error, IndexError):
                        pilot = None
                        aligned_since = None
                        self.data.update(image="",phase="Check camera calibration",
                                         alignment_ready=False,alignment_reason="calibration_error")

    def raw_frame(self):
        """Authenticated, stationary camera snapshot. No motor access."""
        with self.lock:
            if not self.physical or self.run or not self.frames or self.frames.error:
                raise ValueError('Camera not available')
            sample = self.frames.latest
            if not sample or drive.perf_counter()-sample[0]>self.cfg.timeout:
                raise ValueError('Camera not available')
            frame = sample[1].copy()
        ok, payload = cv2.imencode('.png',frame)
        if not ok:
            raise ValueError('Snapshot failed')
        return payload.tobytes()


    def cancel(self, reason):
        with self.lock:
            if self.run:
                self.reason = reason
                self.stop.set()

    def cancelled(self):
        if monotonic() - self.beat > 1 and not self.stop.is_set():
            self.cancel("Phone connection lost")
        return self.stop.is_set()

    def idle_neutral(self):
        """Retry neutral only when no race owns the radio. Start stays latched."""
        try:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                sock.settimeout(drive.COMMAND_PERIOD)
                rc_race.neutral(sock)
        except Exception as error:
            with self.lock:
                self.stop_pending = False
                self.stop_failed = True
                self.stop_status = f"Stop delivery uncertain: {error}. Switch off the car."
        else:
            with self.lock:
                self.stop_pending = False
                self.stop_failed = False
                self.stop_status = "Emergency stop latched. Neutral sent; verify car is stationary."

    def action(self, action, owner, limit, options=None):
        with self.lock:
            if action == "/start":
                valid = limit in (1,5,15,30,60) or (limit is None if self.physical else limit == "live")
                if (self.closing or self.run or self.estop or self.stop_pending
                        or not self.data["image"] or not owner or not valid):
                    raise ValueError
                options = options or {}
                method = options.get("algorithm","pursuit")
                layout = options.get("layout","practice")
                if method not in (("pd","pursuit","visual") if self.physical else ("pd","pursuit")) or layout not in (*TRACKS,"paper","paper-dec25"):
                    raise ValueError
                values = {}
                for name in ("near","far","top","corner","smoothing","gain","rate","kp","kd","threshold"):
                    if name in options:
                        values[name] = float(options[name])
                self.cfg = rc_race.settings(self.physical,method,options.get("tuned"),values)
                self.layout = layout
                self.run = owner
                self.beat = monotonic()
                self.reason = ""
                self.stop.clear()
                self.data.update(limit=None if limit=="live" else limit, elapsed=0, phase="Starting", laps=None if self.physical else 0)
                self.worker = Thread(target=self.execute, args=(limit,), daemon=False)
                self.worker.start()
            elif action == "/stop" and self.physical:
                self.estop = True
                if self.run:
                    self.reason = "Stopped by operator"
                    self.stop.set()
                    self.stop_pending = True
                    self.stop_status = "Emergency stop requested; waiting for motor shutdown."
                elif not self.stop_pending:
                    # No active motor subprocess: send a fresh neutral burst.
                    # The latch blocks all new starts until explicit reset.
                    self.stop_pending = True
                    self.stop_status = "Emergency stop latched; sending neutral."
                    self.neutral_worker = Thread(target=self.idle_neutral,daemon=False)
                    self.neutral_worker.start()
            elif action == "/reset-stop" and self.physical:
                if self.run or self.stop_pending or self.stop_failed:
                    raise ValueError
                self.estop = False
                self.stop_status = ""
            elif self.run and (action == "/stop" or (action == "/leave" and self.run == owner)):
                self.reason = "Stopped by operator"
                self.stop.set()
            elif action == "/state" and self.run == owner and self.run:
                self.beat = monotonic()
            return dict(self.data, active=bool(self.run), reason=self.reason,
                        estop=self.estop, stop_pending=self.stop_pending,
                        stop_failed=self.stop_failed, stop_status=self.stop_status)

    def execute(self, limit):
        try:
            result = self.hardware(limit) if self.physical else self.simulate(limit)
        except Exception as error:
            result = f"Race error: {error}"
        with self.lock:
            self.reason = result if result.startswith("Race error") else self.reason or result
            if result.startswith("Time limit"):
                self.data["elapsed"] = limit
            self.data.update(phase="Finished", speed=0, wheel=50, alignment_ready=False)
            if self.physical and self.estop:
                self.stop_pending = False
                self.stop_failed = result.startswith("Race error")
                self.stop_status = ("Stop delivery uncertain. Switch off the car; retry stop before reset."
                                    if self.stop_failed else
                                    "Emergency stop latched. Control ended; verify car is stationary.")
            self.run = None
            self.stop.clear()

    def display(self, frame, cmd, elapsed, laps, latency, fps):
        if elapsed-self.last_image < .075 and elapsed >= self.last_image:
            return
        self.last_image = elapsed
        image = encode(frame)
        with self.lock:
            self.data.update(image=image,phase="Live simulation" if not self.physical and self.data["limit"] is None else "Racing",wheel=round(cmd.wheel),
                             speed=round(cmd.speed),elapsed=round(elapsed,2),laps=laps,
                             confidence=round(100*cmd.lane.confidence) if cmd.lane else 0,
                             latency=round(latency*1000,1),fps=round(fps,1))

    def session(self, limit, frames):
        self.last_image = -1
        result,folder = rc_race.run(self.cfg,limit,self.layout,frames,self.display,self.cancelled)
        with self.lock:
            self.data.update(laps=result["laps"],recording=folder.name)
        return result["status"]

    def hardware(self, limit):
        if self.frames.error:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                sock.settimeout(drive.COMMAND_PERIOD)
                rc_race.neutral(sock)
            raise ValueError(str(self.frames.error))
        return self.session(limit,self.frames)

    def simulate(self, limit):
        if limit == "live":
            self.last_image = -1
            def publish(frame,cmd,pilot,t,laps,latency,fps):
                if t-self.last_image >= .075:
                    annotated = draw(frame,cmd,pilot.detector.ground,t,laps,latency,fps)
                    self.display(annotated,cmd,t,laps,latency,fps)
            return rc_race.simulate(self.cfg,self.layout,seconds=None,publish=publish,
                                    cancel=self.cancelled,realtime=True)["status"]
        return self.session(limit,None)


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
        if self.path == "/snapshot":
            try:
                return self.reply(self.server.race.raw_frame(),"image/png")
            except (ValueError, cv2.error):
                return self.send_error(409)
        if self.path == "/history":
            rows = []
            for path in sorted(Path("output/races").glob("*/summary.json"),reverse=True)[:20]:
                try:
                    summary = json.loads(path.read_text())
                    config = json.loads((path.parent/"config.json").read_text())
                    rows.append(dict(id=path.parent.name,mode=config["mode"],
                                     algorithm=config["controller"]["algorithm"],summary=summary))
                except (OSError,KeyError,ValueError):
                    continue
            return self.reply(json.dumps(rows).encode(),"application/json")
        if self.path == "/download":
            name = self.headers.get("X-Race","")
            if not re.fullmatch(r"[0-9]{8}-[0-9]{6}-[0-9]{6}",name):
                return self.send_error(404)
            folder = Path("output/races")/name
            if not (folder/"summary.json").is_file():
                return self.send_error(404)
            with tempfile.TemporaryFile() as out:
                with zipfile.ZipFile(out,"w") as z:
                    for item in ("config.json","summary.json","commands.csv","fpv.mp4","overlay.mp4","alignment-failed.png","effective-camera.json"):
                        if (folder/item).is_file():
                            z.write(folder/item,item)
                self.send_response(200)
                self.send_header("Content-Type","application/zip")
                self.send_header("Content-Length",str(out.tell()))
                self.end_headers()
                out.seek(0)
                shutil.copyfileobj(out,self.wfile)
            return
        if self.path not in ("/state", "/start", "/stop", "/leave", "/reset-stop"):
            return self.send_error(404)
        try:
            options = json.loads(self.headers.get("X-Options","{}")) if self.path=="/start" else {}
            if not isinstance(options,dict):
                raise ValueError
            # Stopping must not depend on a valid duration field.
            limit = 0
            if self.path=="/start":
                duration = self.headers.get("X-Limit", "0")
                limit = None if duration == "continuous" else "live" if duration == "live" else int(duration)
            data = self.server.race.action(self.path, self.headers.get("X-Owner"), limit, options)
        except (TypeError,ValueError,OSError,OverflowError):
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
