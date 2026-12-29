"""Race entry points. Only the physical runner opens a motor socket."""
import argparse
import os
from collections import deque
from dataclasses import asdict, replace
import json
from multiprocessing import get_context
from pathlib import Path
import socket
from time import perf_counter, sleep
import cv2
import numpy as np
import drive
from autonomy import Settings, Pilot, Command, camera_model
from benchmark import simulate, simulation_model
from race_log import Recording


def settings(physical,method='pursuit',tuned=False,overrides=None):
    if method=='visual' and not physical:
        raise ValueError('Experimental visual steering requires physical paper-course mode')
    cfg = Settings(algorithm=method)
    if tuned:
        if physical:
            raise ValueError('Simulation presets require physical calibration before deployment')
        preset = Path('output/tuning',method+'.json')
        if not preset.exists():
            preset = Path('docs/benchmarks',method+'.json')
        cfg = Settings(**json.loads(preset.read_text(encoding='utf-8-sig')))
    if physical:
        cfg = replace(cfg,near=.93,far=1.32,lock=10.3,wheelbase=.317,trim=-7.5,
                      top=58,corner=22,rate=420)
        profile = Path('car.json')
        if profile.exists():
            values = json.loads(profile.read_text(encoding='utf-8-sig'))
            values.pop('algorithm',None)
            cfg = replace(cfg,**values)
    return replace(cfg,**(overrides or {})).validate()


def model_for(physical):
    file = Path('calibration.json')
    model = json.loads(file.read_text(encoding='utf-8-sig')) if physical and file.exists() else camera_model(physical)
    if physical:
        model.setdefault('paper_edges',True)
    return model


def motor_bytes(command,cfg):
    if command.speed<=0:
        return 128,128
    scale = np.clip((command.speed-cfg.corner)/max(1.,cfg.top-cfg.corner),0,1)
    throttle = cfg.throttle_min+round(float(scale)*(cfg.throttle_max-cfg.throttle_min))
    if cfg.straight_boost_only and throttle > cfg.throttle_min:
        lane = command.lane
        if (lane is None or lane.inferred or lane.confidence < .9
                or lane.clearance < .14 or abs(lane.error) > .05
                or len(lane.center) < 20 or abs(command.wheel-50-cfg.trim)>6
                or np.ptp(lane.center[:,0]) > .09):
            throttle = cfg.throttle_min
    return 128+round((command.wheel-50)*64/50),128+throttle


def neutral(sock):
    failures = 0
    for _ in range(10):
        try:
            drive.send_command(sock)
        except OSError:
            failures += 1
        sleep(drive.COMMAND_PERIOD)
    if failures:
        raise OSError('Stop delivery uncertain')


def transmit(pipe):
    """Only this subprocess owns the active motor link. Never renew a stale lease."""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.settimeout(drive.COMMAND_PERIOD)
        try:
            pipe.send('ready')
            deadline = perf_counter()+2
            command = (128,128)
            while True:
                while pipe.poll():
                    msg = pipe.recv()
                    if msg is None:
                        return
                    deadline,command = msg
                if perf_counter()>=deadline:
                    return
                drive.send_command(sock,*command)
                sleep(min(drive.COMMAND_PERIOD,max(0,deadline-perf_counter())))
        except EOFError:
            return
        finally:
            neutral(sock)


class Motor:
    def __enter__(self):
        ctx = get_context('spawn')
        self.pipe,child = ctx.Pipe()
        self.worker = ctx.Process(target=transmit,args=(child,))
        self.worker.start()
        child.close()
        if not self.pipe.poll(6) or self.pipe.recv()!='ready':
            self.pipe.close()
            raise OSError('Motor watchdog unavailable')
        return self

    def update(self,deadline,packet):
        if not self.worker.is_alive():
            raise OSError('Motor watchdog stopped')
        self.pipe.send((deadline,packet))

    def __exit__(self,*args):
        try:
            if self.worker.is_alive():
                self.pipe.send(None)
        except BrokenPipeError:
            # A lease can expire between is_alive and send. The worker
            # sends neutral in finally. Check its exit code below.
            pass
        finally:
            self.pipe.close()
            self.worker.join(2)
        if self.worker.exitcode != 0:
            raise OSError('Motor link lost. Stop delivery uncertain.')


class Gate:
    """An optional ArUco marker outside the lane identifies the start line."""
    def __init__(self):
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
        self.last = None
        self.start = None
        self.times = []
        self.count = 0

    def update(self,frame,t):
        corners,ids,_ = self.detector.detectMarkers(cv2.resize(frame,(640,360)))
        if ids is not None and any(i==0 and cv2.contourArea(c)>400 for i,c in zip(ids.ravel(),corners)):
            if self.start is None:
                self.start = t
            elif t-self.last>2 and t-self.start>5:
                self.times.append(t-self.start)
                self.count += 1
                if len(self.times)>100:
                    self.times.pop(0)
                self.start = t
            self.last = t
        return self.count if self.start is not None else None


def physical_race(frames,limit,cfg,model,record,cancel):
    if isinstance(frames,drive.LiveFrames):
        deadline = perf_counter()+10
        stamps = deque(maxlen=15)
        while perf_counter()<deadline:
            if cancel():
                return dict(status='Stopped',laps=None,seconds=0)
            if frames.error:
                raise ValueError(str(frames.error))
            sample = frames.latest
            if sample and (not stamps or sample[0]>stamps[-1]):
                if stamps and sample[0]-stamps[-1]>.12:
                    stamps.clear()
                stamps.append(sample[0])
                if len(stamps)==15 and .35<=stamps[-1]-stamps[0]<=.85:
                    break
            sleep(.005)
        else:
            return dict(status='Unstable camera before arming',laps=None,seconds=0)
    frames.archive = deque(maxlen=32)
    try:
        return follow(frames,limit,cfg,model,record,cancel)
    finally:
        frames.archive = None


def alignment_check(cmd,cfg):
    """Single-frame arming decision, also used in the stationary preview."""
    lane = cmd.lane
    if lane is None:
        return False,'no_lane'
    if lane.confidence < cfg.threshold:
        return False,'low_confidence'
    if lane.clearance <= 0:
        return False,'no_clearance'
    if lane.inferred:
        return False,'inferred_lane'
    if cmd.speed <= 0:
        return False,'zero_speed'
    span = lane.right[0,0]-lane.left[0,0]
    inward = (cmd.wheel-(50+cfg.trim))*lane.error>0
    aligned = abs(lane.error)<.23*cfg.width or (
        inward and lane.confidence>=.78 and lane.clearance>.055
        and abs(lane.error)<.28*span)
    return bool(aligned),'aligned' if aligned else 'position_not_aligned'


def follow(frames,limit,cfg,model,record,cancel):
    continuous = limit is None
    if continuous:
        limit = float('inf')
    pilot,gate = Pilot(cfg,model),Gate()
    if os.getenv('RC_DRIFT_LEAD')=='1' and pilot.preview is not None:
        weights = np.asarray(json.loads(Path('race_drift.json').read_text()),dtype=float)
        if weights.shape!=(7,) or not np.isfinite(weights).all():
            raise ValueError('Invalid drift model')
        pilot.drift_weights = weights
        print('Historical drift steering enabled')
    source_fps = getattr(frames,'fps',25.)
    start = aligned = previous = None
    laps = None
    delays,errors,wheels,clearances = (deque(maxlen=5000) for _ in range(4))
    updates = 0
    status = 'Stopped'
    alignment_counts = {}
    alignment_sample = {}
    last_cmd = Command()
    held = 0
    source_stamps = deque(maxlen=26)
    with Motor() as motor:
        startup = perf_counter()
        while not cancel():
            now = perf_counter()
            if frames.error:
                raise ValueError(str(frames.error))
            if start is not None and now-start>=limit:
                status = 'Time limit reached'
                break
            if start is None and now-startup>8:
                status = 'Alignment failed'
                print("ALIGNMENT DIAGNOSTICS:", json.dumps({
                    "counts": alignment_counts,
                    "last_sample": alignment_sample
                }), flush=True)
                break
            latest = frames.latest
            if latest is None or now-latest[0]>cfg.timeout:
                if previous is not None:
                    status = 'Video stalled'
                    break
                motor.update(now+cfg.timeout,(128,128))
                sleep(.02)
                continue
            if previous is latest:
                sleep(.002)
                continue
            previous = latest
            stamp,frame = latest
            source_stamps.append(stamp)
            cmd = pilot.update(frame,stamp,now-stamp)
            if start is None:
                lane = cmd.lane
                aligned_view,reason = alignment_check(cmd,cfg)
                alignment_counts[reason] = alignment_counts.get(reason, 0) + 1
                alignment_sample = {
                    'reason': reason,
                    'speed': float(cmd.speed),
                    'wheel': float(cmd.wheel),
                    'confidence': float(lane.confidence) if lane else None,
                    'clearance': float(lane.clearance) if lane else None,
                    'error': float(lane.error) if lane else None
                }

                if aligned_view:
                    if aligned is None:
                        aligned = stamp
                    if stamp-aligned>=.5:
                        start = now
                else:
                    aligned = None
                if start is None:
                    pilot.previous = Command()
                    motor.update(stamp+cfg.timeout,(128,128))
                    continue
            elapsed = now-start
            if not delays:
                # Some receivers report 30 fps while delivering 25. Estimate
                # the actual cadence from the pre-race alignment interval.
                measured = (len(source_stamps)-1)/(stamp-source_stamps[0])
                if 10<=measured<=60:
                    source_fps = round(measured)
            # Drain skipped frames to video only. Control always uses the newest.
            if len(frames.archive)==frames.archive.maxlen and delays:
                raise RuntimeError('Capture archive overflow')
            while frames.archive and frames.archive[0][0] <= stamp:
                ts,image = frames.archive.popleft()
                if ts < stamp and ts>=start:
                    held += 1
                    record(image,Command(wheel=last_cmd.wheel,speed=last_cmd.speed),pilot,
                           ts-start,laps,0.,source_fps,ts,motor_bytes(last_cmd,cfg),None)
            laps = gate.update(frame,elapsed)
            end = perf_counter()
            if end-stamp>=cfg.timeout or end-start>=limit or cancel():
                status = ('Video stalled' if end-stamp>=cfg.timeout else
                          'Time limit reached' if end-start>=limit else 'Stopped')
                break
            packet = motor_bytes(cmd,cfg)
            motor.update(min(stamp+cfg.timeout,start+limit),packet)
            delays.append(end-stamp)
            updates += 1
            wheels.append(cmd.wheel)
            if cmd.lane:
                errors.append(abs(cmd.lane.error))
                clearances.append(cmd.lane.clearance)
            if len(source_stamps)>1:
                pilot.live_fps = (len(source_stamps)-1)/max(.001,stamp-source_stamps[0])
            last_cmd = cmd
            record(frame,cmd,pilot,max(0.,stamp-start),laps,end-now,source_fps,stamp,packet,end-stamp)
            if not cmd.speed:
                status = 'Lane lost'
                break
            if not continuous and laps and laps >= 1:
                status = 'Lap completed'
                break
    if hasattr(record,'folder'):
        # Store actual effective projection after stopping the motor.
        effective = pilot.detector.ground.model
        try:
            (record.folder/'effective-camera.json').write_text(json.dumps(effective,indent=2))
        except (OSError,TypeError) as exc:
            print('Could not save effective camera model:',exc,flush=True)
    if status == 'Alignment failed' and previous is not None and hasattr(record,'folder'):
        # Keep a reproducible raw input even when the race never starts.
        try:
            if not cv2.imwrite(str(record.folder/'alignment-failed.png'), previous[1]):
                print('Could not save alignment frame', flush=True)
        except (OSError,cv2.error) as exc:
            print('Could not save alignment frame:', exc, flush=True)
    return dict(status=status,laps=laps,lap_times=gate.times,seconds=elapsed if delays else 0.,
                mean_lap_s=float(np.mean(gate.times)) if gate.times else None,
                mean_decode_to_dispatch_ms=1000*float(np.mean(delays)) if delays else None,
                mean_near_offset_m=float(np.mean(errors)) if errors else None,
                max_near_offset_m=max(errors,default=None),minimum_estimated_clearance_m=min(clearances,default=None),
                steering_rms_delta=float(np.mean(np.diff(wheels)**2)**.5) if len(wheels)>1 else None,
                departures=None,mean_speed_m_s=None,source_fps=source_fps,held_frames=held,
                control_fps=updates/elapsed if delays and elapsed>0 else None)


def run(cfg,limit,layout='practice',frames=None,display=None,cancel=lambda:False):
    if limit is None and frames is None:
        raise ValueError('Continuous mode requires a physical camera')
    if limit is not None and not 0<limit<=60:
        raise ValueError('Duration must be in (0,60]')
    physical = frames is not None
    model = model_for(True) if physical else simulation_model(cfg)
    config = dict(mode='physical' if physical else 'simulation',layout=None if physical else layout,
                  controller=asdict(cfg.validate()),camera=model,limit=limit)
    record = Recording(config,display)
    result = dict(status='Interrupted')
    try:
        if physical:
            result = physical_race(frames,limit,cfg,model,record,cancel)
        else:
            result = simulate(cfg,layout,limit,publish=record,cancel=cancel,realtime=True)
    except Exception as exc:
        result['status'] = str(exc)
        raise
    finally:
        record.finish(result)
    if physical and limit is not None and result.get('frames',0)>0:
        # Train only after the motor watchdog has shut down and the log is closed.
        from drift_replay import learn_after_drive
        try:
            learn_after_drive(record.folder)
        except (OSError, ValueError, KeyError) as exc:
            print('Skipped drift analysis:', exc)
    return result,record.folder


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--car',action='store_true')
    duration = p.add_mutually_exclusive_group()
    duration.add_argument('--seconds',type=float,default=5)
    duration.add_argument('--continuous',action='store_true',help='Keep driving across laps until stopped or a fault occurs')
    p.add_argument('--algorithm',choices=['pursuit','pd','mpc','visual'],default='pursuit')
    p.add_argument('--layout',choices=['practice','compact','paper','paper-dec25'],default='practice')
    p.add_argument('--tuned',action='store_true')
    p.add_argument('--config',type=Path)
    p.add_argument('--preview',action='store_true')
    args = p.parse_args()
    if args.continuous:
        if not args.car:
            p.error('--continuous requires --car')
        args.seconds = None
        args.preview = True
    cfg = settings(args.car,args.algorithm,args.tuned,json.loads(args.config.read_text(encoding='utf-8-sig')) if args.config else {})
    if args.car and os.name == 'nt':
        from car_wifi import ensure_car_wifi
        try:
            ensure_car_wifi()
        except RuntimeError as exc:
            p.exit(1, f'{exc}\n')
    frames = drive.LiveFrames() if args.car else None
    if frames:
        frames.start()
    latest = []
    def show(image,*_):
        latest[:] = [image]
    def cancel():
        if args.preview and latest:
            cv2.imshow(drive.WINDOW,latest[0])
            return cv2.waitKey(1)&255 in (27,113) or cv2.getWindowProperty(drive.WINDOW,cv2.WND_PROP_VISIBLE)<1
        return False
    try:
        print(run(cfg,args.seconds,args.layout,frames,show,cancel))
    finally:
        if frames:
            frames.stop.set()
            frames.join()
        cv2.destroyAllWindows()
