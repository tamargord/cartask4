"""Optional single-run dashboard. The network can request a stop but cannot arm motors."""
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import socket
from threading import Event, Thread

import cv2


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, data, mime):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path != "/":
            return self.send_error(404)
        self.reply(Path(__file__).with_name("precision.html").read_bytes(), "text/html; charset=utf-8")

    def do_POST(self):
        panel = self.server.panel
        key = self.headers.get("X-Key", "")
        if not key.isascii() or not secrets.compare_digest(key, panel.key):
            return self.send_error(403)
        if self.path == "/stop":
            panel.stop.set()
        elif self.path != "/state":
            return self.send_error(404)
        # Encode in the request thread, never in the control loop.
        frame, data = panel.latest
        if frame is not None:
            small = cv2.resize(frame, (640, round(640 * frame.shape[0] / frame.shape[1])))
            jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 76])[1]
            data = dict(data, image=base64.b64encode(jpg).decode())
        self.reply(json.dumps(dict(data, mode=panel.mode, stopping=panel.stop.is_set())).encode(),
                   "application/json")


class Dashboard:
    def __init__(self, mode, host="0.0.0.0", port=8080):
        self.mode = mode
        self.stop = Event()
        self.key = secrets.token_urlsafe(18)
        self.latest = (None, {})
        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.panel = self

    def __enter__(self):
        host, port = self.server.server_address
        addresses = [host]
        if host == "0.0.0.0":
            addresses = ["127.0.0.1"]
            try:
                addresses.extend(socket.gethostbyname_ex(socket.gethostname())[2])
            except OSError:
                pass
            # Determine the local interface for the car without transmitting a packet.
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                    sock.connect(("172.16.11.1", 23458))
                    addresses.append(sock.getsockname()[0])
            except OSError:
                pass
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        for ip in dict.fromkeys(addresses):
            print(f"Dashboard on trusted Wi-Fi  http://{ip}:{port}/#{self.key}", flush=True)
        return self

    def publish(self, overlay, lane, cmd, elapsed):
        self.latest = (overlay, dict(seconds=round(elapsed, 1), wheel=round(cmd.wheel, 1),
                                    speed=round(cmd.speed, 1), state=lane.state.value,
                                    dashes=lane.dash_count, source=lane.note))

    def __exit__(self, *args):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
