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
from race_log import draw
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
        self.run = None
        self.reason = ""
        self.last_image = 0
        self.data = dict(mode="Physical car" if physical else "Simulation", phase="Connecting",
                         elapsed=0, wheel=50, speed=0, laps=None, image="", limit=None if physical else 60)
        self.frames = None
        self.testing = False
        self.wizard = None
        self.revision = 0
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
        model = rc_race.model_for(True)
        cfg = rc_race.settings(True,"dashes")
        pilot = rc_race.Pilot(cfg,model)
        revision = self.revision
        stamp = None
        while not self.frames.stop.wait(.1):
            with self.lock:
                if self.run and self.data["phase"] != "Starting":
                    stamp = None
                    continue
                if revision != self.revision:
                    model = rc_race.model_for(True)
                    cfg = rc_race.settings(True,"dashes")
                    revision = self.revision
                    stamp = None
                latest = self.frames.latest
                if self.frames.error or not latest or drive.perf_counter() - latest[0] > drive.MAX_FRAME_AGE:
                    self.data.update(image="", phase="Camera unavailable",bird="",prediction="No road",guidance="Stop",confidence=0,scanReady=False)
                    stamp = None
                else:
                    try:
                        if stamp == latest[0]:
                            continue
                        if stamp is None or latest[0]-stamp >= cfg.timeout:
                            pilot = rc_race.Pilot(cfg,model)
                        stamp = latest[0]
                        cmd = pilot.update(latest[1],stamp)
                        self.data.update(scan_info(cmd))
                        lane = cmd.lane
                        frame = draw(latest[1],cmd,pilot.detector.ground,0,None,0,0,labels=False)
                        ready = bool(cmd.speed and lane and not lane.inferred)
                        phase = "Road detected" if ready else "Looking for road"
                        self.data.update(image=encode(frame),phase="Starting" if self.run else phase,
                                         scanReady=ready,confidence=round(100*lane.confidence) if lane else 0,
                                         inferred=bool(lane and lane.inferred),fps=0)
                    except (ValueError, cv2.error, IndexError):
                        self.data.update(image="",phase="Check camera calibration",scanReady=False)


    def tools(self, action, values):
        from src.web.calibration import Wizard
        with self.lock:
            if self.run or not self.physical:
                raise ValueError("Stop driving before using camera tools.")
            if action in ("/test","/exit-test"):
                self.testing = action == "/test"
                if not self.testing:
                    self.wizard = None
            elif not self.testing:
                raise ValueError("Enable test mode first.")
            elif action in ("/motion","/clear-motion"):
                from motion_model import Motion
                if action == "/motion":
                    model = rc_race.model_for(True)
                    if not model.get("units_per_mm"):
                        raise ValueError("Apply checkerboard calibration first for the road scale.")
                    motion = Motion.parse(values)
                    if motion.body_mm*model["units_per_mm"]>=self.cfg.width:
                        raise ValueError("Car width must be smaller than the calibrated road width.")
                    motion.save()
                else:
                    Path("motion.local.json").unlink(missing_ok=True)
                self.revision += 1
                self.data.update(scanReady=False)
            elif action == "/reset-calibration":
                self.wizard = None
            elif action == "/save-calibration" and self.wizard:
                self.wizard.save()
                self.revision += 1
                self.data.update(scanReady=False)
                self.wizard = None
            elif action == "/capture":
                latest = self.frames.latest
                if not latest or self.frames.error or drive.perf_counter()-latest[0]>self.cfg.timeout:
                    raise ValueError("Camera unavailable.")
                if self.wizard is None:
                    self.wizard = Wizard()
                self.wizard.capture(latest[1],values,self.cfg.width)
            else:
                raise ValueError("No calibration available.")
            return self.tool_state()

    def tool_state(self):
        model = self.wizard.model if self.wizard else None
        return dict(testing=self.testing,poses=len(self.wizard.points) if self.wizard else 0,
                    motionProfile=bool(self.physical and Path("motion.local.json").exists()),revision=self.revision,rms=round(model["rms_px"],3) if model else None)

    def cancel(self, reason):
        with self.lock:
            if self.run:
                self.reason = reason
                self.stop.set()

    def cancelled(self):
        if monotonic() - self.beat > 1 and not self.stop.is_set():
            self.cancel("Phone connection lost")
        return self.stop.is_set()

    def action(self, action, owner, limit, options=None):
        with self.lock:
            if action == "/start":
                valid = limit in (1,5,15,30,60) or (limit is None if self.physical else limit == "live")
                if self.testing or self.closing or self.run or not self.data["image"] or not owner or not valid:
                    raise ValueError
                options = options or {}
                method = options.get("algorithm","pursuit")
                layout = options.get("layout","practice")
                if method not in ("pd","pursuit","dashes") or layout not in (*TRACKS,"paper","paper-dec25"):
                    raise ValueError
                if method == "dashes":
                    if options.get("tuned"):
                        raise ValueError
                    if self.physical and (not self.data.get("scanReady") or not self.frames.latest
                            or drive.perf_counter()-self.frames.latest[0] >= self.cfg.timeout):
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
                self.data.update(algorithm=method,scanReady=False,limit=None if limit=="live" else limit, elapsed=0, phase="Starting", laps=None if self.physical else 0)
                self.worker = Thread(target=self.execute, args=(limit,), daemon=False)
                self.worker.start()
            elif self.run and (action == "/stop" or (action == "/leave" and self.run == owner)):
                self.reason = "Stopped by operator"
                self.stop.set()
            elif action == "/state" and self.run == owner and self.run:
                self.beat = monotonic()
            return dict(self.data, active=bool(self.run), reason=self.reason,**self.tool_state())

    def execute(self, limit):
        try:
            result = self.hardware(limit) if self.physical else self.simulate(limit)
        except Exception as error:
            result = f"Race error: {error}"
        with self.lock:
            self.reason = result if result.startswith("Race error") else self.reason or result
            if result.startswith("Time limit"):
                self.data["elapsed"] = limit
            self.data.update(phase="Finished", speed=0, wheel=50,scanReady=False,fps=0)
            self.run = None
            self.stop.clear()

    def display(self, frame, cmd, elapsed, laps, latency, fps):
        if elapsed-self.last_image < .075 and elapsed >= self.last_image:
            return
        self.last_image = elapsed
        image = encode(frame)
        with self.lock:
            self.data.update(scan_info(cmd))
            self.data.update(image=image,phase="Live simulation" if not self.physical and self.data["limit"] is None else "Racing",wheel=round(cmd.wheel),
                             speed=round(cmd.speed),elapsed=round(elapsed,2),laps=laps,
                             confidence=round(100*cmd.lane.confidence) if cmd.lane else 0,
                             inferred=bool(cmd.lane and cmd.lane.inferred),latency=round(latency*1000,1),fps=round(fps,1))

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


def scan_info(cmd):
    return dict(centerDistance=getattr(cmd,"center_distance_cm",None),bird=encode(cmd.bird) if cmd.bird is not None else "",
                prediction=cmd.prediction,guidance=cmd.guidance,
                suggestedWheel=round(cmd.wheel),suggestedSpeed=round(cmd.speed))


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
        if self.path == "/check" and getattr(self.server,"guest",False):
            return self.reply(self.server.challenge,"text/plain")
        if self.path != "/":
            return self.send_error(404)
        self.reply(Path(__file__).with_name("index.html").read_bytes(), "text/html; charset=utf-8")

    def do_POST(self):
        if getattr(self.server,"guest",False) and self.path not in ("/start","/state","/stop","/leave"):
            return self.send_error(403)
        if self.path == "/pair":
            pairing = getattr(self.server, "pairing", None)
            if pairing and pairing.accept(self.headers.get("X-Pair-Code", "")):
                return self.reply(self.server.key.encode(), "text/plain")
            return self.send_error(403)
        if not secrets.compare_digest(self.headers.get("X-Key", ""), self.server.key):
            return self.send_error(403)
        sharing = getattr(self.server,"sharing",None)
        if self.path in ("/test","/exit-test","/capture","/reset-calibration","/save-calibration","/motion","/clear-motion"):
            if self.client_address[0] != "127.0.0.1":
                return self.send_error(403)
            try:
                values = json.loads(self.headers.get("X-Calibration","{}"))
                result = self.server.race.tools(self.path,values)
            except (KeyError,TypeError,ValueError,cv2.error,OSError) as error:
                result = dict(error=str(error))
            return self.reply(json.dumps(result).encode(),"application/json")
        if sharing and self.path in ("/share","/revoke","/sharing"):
            if self.client_address[0] != "127.0.0.1":
                return self.send_error(403)
            try:
                if self.path == "/share":
                    private = self.headers.get("X-Network") == "private"
                    sharing.start(self.headers.get("X-Access") == "control",remote_endpoint()[0] if private else None)
                elif self.path == "/revoke":
                    sharing.close()
                return self.reply(json.dumps(sharing.status()).encode(),"application/json")
            except (ValueError,OSError):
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
                    for item in ("config.json","summary.json","commands.csv","fpv.mp4","overlay.mp4"):
                        if (folder/item).is_file():
                            z.write(folder/item,item)
                self.send_response(200)
                self.send_header("Content-Type","application/zip")
                self.send_header("Content-Length",str(out.tell()))
                self.end_headers()
                out.seek(0)
                shutil.copyfileobj(out,self.wfile)
            return
        if self.path not in ("/state", "/start", "/stop", "/leave"):
            return self.send_error(404)
        try:
            options = json.loads(self.headers.get("X-Options","{}")) if self.path=="/start" else {}
            if not isinstance(options,dict):
                raise ValueError
            duration = self.headers.get("X-Limit", "0")
            limit = None if duration == "continuous" else "live" if duration == "live" else int(duration)
            data = self.server.race.action(self.path, self.headers.get("X-Owner"), limit, options)
        except (TypeError,ValueError,OSError,OverflowError):
            return self.send_error(409)
        data["canShare"] = bool(sharing and self.client_address[0]=="127.0.0.1")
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
        from src.web.sharing import Sharing
        server.sharing = Sharing(race,Handler)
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
            server.sharing.close()
            if service:
                service.close()


if __name__ == "__main__":
    main()
