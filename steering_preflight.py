"""Stationary steering-only hardware check. Never commands propulsion.

Close EVERY other car controller first. Secure the toy on stable blocks so
all driven wheels are clear of the floor; keep fingers away from moving parts.
Power off immediately if any unexpected motion occurs. UDP is unacknowledged.
"""
import socket
from time import sleep
import drive

STEPS = (
    (128,"Protocol neutral"),
    (108,"Configured straight command"),
    (97,"Old run: strongest left command"),
    (89,"Second run: strongest left command"),
    (66,"Visual mode: stronger left command"),
    (128,"Protocol neutral"),
    (190,"Right command"),
    (128,"Protocol neutral"),
)


def run(sock,send=drive.send_command,pause=sleep,announce=print):
    """No non-neutral throttle is emitted, including on cancellation."""
    try:
        for value,label in STEPS:
            announce(f"{value}: {label}",flush=True)
            for _ in range(30):
                send(sock,value,128)
                pause(.05)
    finally:
        # Do not leave steering applied after a normal exit or Ctrl-C.
        failures=0
        for _ in range(10):
            try:
                send(sock,128,128)
            except OSError:
                failures+=1
            pause(.05)
        if failures:
            raise OSError('Neutral delivery uncertain')


def main():
    print(__doc__)
    if input('Type YES only after securing the stationary car and closing APEX: ').strip()!='YES':
        print('Cancelled. No commands sent.')
        return
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.settimeout(.1)
            run(sock)
        print('Neutral packets sent. Verify physically stationary, then switch off.')
    except (OSError,KeyboardInterrupt):
        print('Check interrupted; stop delivery is not confirmed. Switch off the car.')
        raise SystemExit(1)


if __name__=='__main__':
    main()
