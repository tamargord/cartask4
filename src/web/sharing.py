"""One temporary HTTPS guest session, served separately from the owner API."""
from http.server import ThreadingHTTPServer
from pathlib import Path
import re
import secrets
import tempfile
import subprocess
from threading import Lock, Thread, Timer
from time import monotonic, sleep
from urllib.request import urlopen


class GuestAccess:
    def __init__(self, race, control):
        self.race = race
        self.control = control
        self.lock = Lock()
        self.expires = monotonic()+1800
        self.prefix = 'guest-'+secrets.token_hex(12)+'-'

    def action(self, path, owner, limit, options):
        with self.lock:
            if monotonic() >= self.expires or not owner or len(owner)>128:
                raise ValueError
            if path not in ('/state','/start','/stop','/leave'):
                raise ValueError
            if not self.control and path != '/state':
                raise ValueError
            if path == '/start':
                # No guest overrides of motor limits or steering configuration.
                options = dict(algorithm='dashes',layout=options.get('layout','practice'))
                limit = None if self.race.physical else 'live'
            result = self.race.action(path,self.prefix+owner,limit,options)
            result.pop('recording',None)
            if result.get('reason','').startswith('Race error'):
                result['reason'] = 'Drive failed. Ask the host to check the car.'
            result.update(guest=True,control=self.control)
            return result

    def revoke(self):
        with self.lock:
            self.expires = 0
            with self.race.lock:
                if (self.race.run or '').startswith(self.prefix):
                    self.race.reason = 'Guest access ended'
                    self.race.stop.set()


class Sharing:
    def __init__(self, race, handler):
        self.race, self.handler = race, handler
        self.lock = Lock()
        self.session = None
        self.message = ''

    def status(self):
        with self.lock:
            if not self.session:
                return dict(message=self.message)
            guest,server,process,url = self.session
            return dict(url=url,private=process is None,control=guest.control,remaining=max(0,int(guest.expires-monotonic())),
                        message='Link ready' if url else 'Checking public connection...')

    def start(self,control,private_ip=None):
        with self.lock:
            if self.session:
                raise ValueError
            guest = GuestAccess(self.race,control)
            server = ThreadingHTTPServer((private_ip or '127.0.0.1',8080 if private_ip else 0),self.handler)
            server.key = secrets.token_urlsafe(32)
            server.race = guest
            server.guest = True
            server.challenge = secrets.token_hex(16).encode()
            try:
                proc = None
                if not private_ip:
                    Path('output').mkdir(exist_ok=True)
                    server.temp = tempfile.TemporaryDirectory()
                    folder = server.temp.name
                    key = str(Path(folder)/'guest')
                    flags = getattr(subprocess,'CREATE_NO_WINDOW',0)
                    subprocess.run(['ssh-keygen','-q','-t','ed25519','-N','','-f',key],
                                   check=True,creationflags=flags,timeout=8)
                    proc = subprocess.Popen(['ssh','-T','-F','none','-p','443','-i',key,
                        '-o','IdentitiesOnly=yes','-o','BatchMode=yes','-o','IdentityAgent=none',
                        '-o','StrictHostKeyChecking=accept-new','-o','UserKnownHostsFile=output/apex_known_hosts',
                        '-o','ConnectTimeout=10','-o','ServerAliveInterval=20','-o','ExitOnForwardFailure=yes',
                        f'-R0:127.0.0.1:{server.server_port}','free.pinggy.io'],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,text=True,encoding='utf8',errors='replace',
                        creationflags=flags)
            except (OSError,subprocess.SubprocessError) as exc:
                server.server_close()
                if hasattr(server,"temp"):
                    server.temp.cleanup()
                raise ValueError from exc
            url = f'http://{private_ip}:8080/#{server.key}' if private_ip else ''
            self.session = [guest,server,proc,url]
            Thread(target=server.serve_forever,daemon=True).start()
            if proc:
                Thread(target=self.monitor,args=(proc,),daemon=True).start()
            timer = Timer(1800,self.close,args=(guest,'Link expired'))
            timer.daemon = True
            timer.start()

    def monitor(self,proc):
        started = False
        address = None
        with proc.stdout:
            for line in proc.stdout:
                match = re.search(r'https://[a-z0-9-]+[.](?:run[.]pinggy-free[.]link|free[.]pinggy[.]net)\b',line)
                if match:
                    address = match.group()
                if address and not started:
                    Thread(target=self.verify,args=(proc,address),daemon=True).start()
                    started = True
        self.close(proc,'Tunnel disconnected. Check internet access and try again.')

    def verify(self,proc,address):
        # Verify a random per-session challenge. Never send the guest key to a probe.
        with self.lock:
            if not self.session or self.session[2] is not proc:
                return
            server = self.session[1]
        for _ in range(36):
            if proc.poll() is not None:
                return
            try:
                with urlopen(address+'/check',timeout=4) as response:
                    ok = response.geturl()==address+'/check' and response.read(80)==server.challenge
                if ok:
                    with self.lock:
                        if self.session and self.session[2] is proc:
                            self.session[3] = address+'/#'+server.key
                    return
            except (OSError,ValueError):
                pass
            sleep(3)
        self.close(proc,'Public link unavailable. Try again or use Tailscale.')

    def close(self,expected=None,message='Link revoked'):
        with self.lock:
            if not self.session or (expected and expected not in (self.session[0],self.session[2])):
                return
            guest,server,proc,_ = self.session
            self.session = None
            self.message = message
            guest.revoke()
        if proc and proc.poll() is None:
            proc.terminate()
        server.shutdown()
        server.server_close()
        if proc:
            proc.wait()
            server.temp.cleanup()
