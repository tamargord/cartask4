"""Closed-loop image-only benchmark. Truth is restricted to the evaluator."""
import argparse
from itertools import count
import json
from collections import deque
from dataclasses import asdict, replace
from pathlib import Path
from time import perf_counter, sleep
import cv2
import numpy as np
from simulator import Track, TRACKS, Camera, Car, SUBSTEPS, FPS
from paper_track import PaperTrack
from autonomy import Pilot, Settings, camera_model, Command


def world(layout,offset=0.,reverse=False,width=.66,focal=175.):
    if layout in TRACKS:
        track = Track(*TRACKS[layout])
        car = Car(track.straight/2,-track.radius,np.pi if reverse else 0.)
    else:
        track = PaperTrack(width,dec25=layout=='paper-dec25')
        car = Car(*track.pose(reverse))
    car.x += float(offset*np.sin(car.heading))
    car.y -= float(offset*np.cos(car.heading))
    return track,car,Camera(track,focal=focal)


def simulation_model(cfg,focal=175.):
    model = camera_model(focal=focal)
    # simulator.Car uses a symmetric, zero-trim bicycle steering model.
    model["bicycle"] = True
    model["first"] = max(.26,.1+cfg.width*focal/640)
    return model


def simulate(cfg,layout='practice',seconds=60,offset=0.,reverse=False,stress=False,
             publish=None,cancel=lambda:False,realtime=False,disconnect=None,width=.66,focal=175.):
    track,car,camera = world(layout,offset,reverse,width,focal)
    model = simulation_model(cfg,focal)
    pilot = Pilot(cfg,model)
    from turn_memory import TurnMemory
    memory = TurnMemory() if cfg.algorithm=='dashes' else None
    position = track.coordinates(car.x,car.y)[0]
    frames,commands = deque(),deque()
    rng = np.random.default_rng(42)
    live = seconds is None
    # Live preview has no recording or end-of-race statistics.
    laps = []
    lap_count = 0
    errors,speeds,wheels,times = (deque(maxlen=1 if live else None) for _ in range(4))
    distance = 0.
    minimum = track.clearance(car.x,car.y)
    status = 'Time limit reached'
    motion = Command()
    start = perf_counter()
    lag,radio = round(cfg.camera_delay*FPS),round(cfg.radio_delay*FPS)
    elapsed = 0.
    for i in (count() if live else range(round(seconds*FPS))):
        now = i/FPS
        if cancel():
            status = 'Stopped'
            break
        frame = camera.render(car)
        if stress:
            if 4 <= i%75 <= 8:
                frame[260:280,:210] = 190
            frame[:, :320] = cv2.convertScaleAbs(frame[:,:320],alpha=.68)
            noise = rng.normal(0,4,frame.shape[:2]).astype(np.int16)
            frame = np.clip(frame.astype(np.int16)+noise[:,:,None],0,255).astype(np.uint8)
            frame = cv2.blur(frame,(7,1))
        # Keep evaluator position paired with the delayed image, outside Pilot.
        frames.append((frame,abs(float(track.coordinates(car.x,car.y)[1]))))
        if len(frames)>lag:
            image,center_distance = frames.popleft()
            before = perf_counter()
            cmd = pilot.update(image,now,lag/FPS)
            if memory is not None:
                memory.observe(image,cmd,now,lap_count,cfg)
            times.append(perf_counter()-before)
            if disconnect is not None and now>=disconnect:
                cmd = Command()
                status = 'Communication interrupted'
            commands.append(cmd)
            if len(commands)>radio:
                motion = commands.popleft()
            wheels.append(cmd.wheel)
            if publish:
                cmd.center_distance_cm = round(100*center_distance,2)
                publish(image,cmd,pilot,now,lap_count,times[-1],FPS)
            if not cmd.speed:
                if status.startswith('Time'):
                    status = 'Video stalled' if lag/FPS>=cfg.timeout else 'Lane lost'
                break
        for _ in range(SUBSTEPS):
            car.step(motion.wheel,motion.speed,1/(FPS*SUBSTEPS))
            minimum = min(minimum,track.clearance(car.x,car.y))
        current,error = track.coordinates(car.x,car.y)
        distance += (-1 if reverse else 1)*((current-position+track.length/2)%track.length-track.length/2)
        position = current
        errors.append(abs(float(error)))
        speeds.append(car.speed)
        elapsed = (i+1)/FPS
        if minimum<0:
            status = 'Left lane'
            break
        if distance >= (lap_count+1)*track.length:
            lap_count += 1
            if not live:
                laps.append(elapsed)
        if realtime:
            sleep(max(0,start+elapsed-perf_counter()))
    if live:
        return dict(status=status,seconds=elapsed,laps=lap_count)
    return dict(layout=layout,algorithm=cfg.algorithm,status=status,seconds=elapsed,
                memory_brakes=memory.hints if memory else 0,
                laps=len(laps),lap_times=np.diff([0]+laps).round(3).tolist(),
                mean_lap_s=laps[-1]/len(laps) if laps else None,departures=int(minimum<0),
                mean_error_m=float(np.mean(errors)) if errors else None,max_error_m=max(errors,default=None),
                clearance_m=float(minimum),steering_rms_delta=float(np.mean(np.diff(wheels)**2)**.5) if len(wheels)>1 else None,
                mean_speed_m_s=float(np.mean(speeds)) if speeds else 0.,
                wall_fps=len(times)/max(.001,perf_counter()-start),source_fps=FPS,
                processing_ms=1000*np.mean(times) if times else None,
                modeled_latency_ms=1000*((lag+radio)/FPS+np.mean(times)) if times else None,
                progress=float(distance/track.length))




def evaluate(job):
    cfg,params = job
    cv2.setNumThreads(1)
    result = simulate(cfg,**params)
    return dict(config=asdict(cfg),scenario=params,result=result)


def search(count, workers, output):
    from concurrent.futures import ProcessPoolExecutor
    rng = np.random.default_rng(7)
    output.mkdir(exist_ok=True,parents=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for method in ('pursuit','pd'):
            configs = [Settings(algorithm=method)]
            for _ in range(count):
                configs.append(Settings(algorithm=method,near=rng.uniform(.29,.44),
                    far=rng.uniform(.55,.79),gain=rng.uniform(.95,1.35),
                    smoothing=rng.uniform(.53,.88),kp=rng.uniform(1.75,3.2),
                    kd=rng.uniform(.025,.16),top=rng.uniform(60,82),
                    corner=rng.uniform(30,46),acceleration=rng.uniform(60,120),
                    braking=rng.uniform(200,390),threshold=rng.uniform(.38,.55)))
            scenarios = [dict(layout='compact',seconds=30,offset=.025),
                         dict(layout='paper-dec25',seconds=60),dict(layout='paper',seconds=60)]
            jobs = [(c,s) for c in configs for s in scenarios]
            runs = list(pool.map(evaluate,jobs))
            def rank(i):
                rows = [r['result'] for r in runs[3*i:3*i+3]]
                return (sum(r['laps']>0 and r['status']=='Time limit reached' for r in rows),
                        -sum(r['departures'] for r in rows),sum(r['laps'] for r in rows),
                        sum(r['progress'] for r in rows),min(r['clearance_m'] for r in rows))
            winner = max(range(len(configs)),key=rank)
            (output/(method+'.json')).write_text(json.dumps(asdict(configs[winner]),indent=2))
            (output/(method+'-search.json')).write_text(json.dumps(runs,indent=2))
            print(method,winner,rank(winner),flush=True)


def compare(workers,output):
    from concurrent.futures import ProcessPoolExecutor
    output.mkdir(exist_ok=True,parents=True)
    jobs = []
    for method in ('pursuit','pd'):
        file = output/(method+'.json')
        cfg = Settings(**json.loads(file.read_text())) if file.exists() else Settings(algorithm=method)
        jobs += [(cfg,dict(layout=name)) for name in ('practice','compact','paper','paper-dec25')]
        jobs += [(cfg,dict(layout='compact',offset=.04,reverse=True,stress=True)),
                 (replace(cfg,camera_delay=.12),dict(layout='practice',reverse=True,offset=-.04)),
                 (replace(cfg,camera_delay=.32),dict(layout='practice')),
                 (cfg,dict(layout='practice',disconnect=1.5))]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        results = []
        for r in pool.map(evaluate,jobs):
            results.append(r)
            (output/'benchmark.json').write_text(json.dumps(results,indent=2))
            row = r['result']
            print(row['algorithm'],row['layout'],row['status'],row['laps'],row['seconds'],flush=True)


def sensitivity(output):
    cases = [dict(layout='practice',focal=405.,seconds=15),
             dict(layout='paper-dec25',width=.58,seconds=15),
             dict(layout='paper-dec25',width=.74,seconds=15)]
    rows = [evaluate((Settings(),case)) for case in cases]
    (output/'sensitivity.json').write_text(json.dumps(rows,indent=2))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--search',type=int,default=0)
    parser.add_argument('--workers',type=int,default=2)
    parser.add_argument('--output',type=Path,default=Path('output/tuning'))
    args = parser.parse_args()
    if args.search:
        search(args.search,args.workers,args.output)
    compare(args.workers,args.output)
    sensitivity(args.output)
