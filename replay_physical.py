"""Offline replay of a timed physical race; never opens a network or motor.

Usage: python replay_physical.py output/races/<race-id>
Compares commands from the compressed original FPV recording with logged
commands, not a new trajectory or measured vehicle response.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from autonomy import Pilot, Settings
from rc_race import motor_bytes


def replay(folder,algorithm=None):
    folder=Path(folder)
    config=json.loads((folder/'config.json').read_text())
    if config.get('mode')!='physical':
        raise ValueError('Expected a physical race')
    values=dict(config['controller'])
    if algorithm: values['algorithm']=algorithm
    settings=Settings(**values).validate()
    pilot=Pilot(settings,config['camera'])
    with (folder/'commands.csv').open(newline='') as stream:
        logged=list(csv.DictReader(stream))
    cap=cv2.VideoCapture(str(folder/'fpv.mp4'))
    results=[]
    try:
        for i,row in enumerate(logged):
            if int(row['frame'])!=i:
                raise ValueError('Frame sequence is not contiguous')
            ok,frame=cap.read()
            if not ok:
                raise ValueError('FPV video shorter than command log')
            t=float(row['time'])
            if results and t<=results[-1]['time']:
                raise ValueError('Non-increasing capture times')
            age=float(row['decode_to_dispatch_ms'] or 0)/1000.
            cmd=pilot.update(frame,t,age)
            steering,throttle=motor_bytes(cmd,settings)
            results.append(dict(time=t,frame=i,logged_wheel=float(row['wheel']),
                                replay_wheel=cmd.wheel,logged_speed=float(row['speed']),
                                replay_speed=cmd.speed,logged_throttle=int(row['throttle_byte']),
                                replay_throttle=throttle,corner_cue=pilot.corner_bias,
                                logged_confidence=float(row['confidence']),
                                replay_confidence=cmd.lane.confidence if cmd.lane else 0.))
        if cap.read()[0] or not results:
            raise ValueError('Video and command log counts differ or are empty')
    finally:
        cap.release()
    return results


def report(rows):
    strong=[r for r in rows if abs(r['corner_cue'])>=.5]
    first=next((r for r in rows if abs(r['corner_cue'])>=.3),None)
    return dict(frames=len(rows),
                first_moderate_corner_s=round(first['time'],3) if first else None,
                strong_corner_frames=len(strong),
                strong_corner_logged_mean_speed=round(float(np.mean([r['logged_speed'] for r in strong])),2) if strong else None,
                strong_corner_replay_mean_speed=round(float(np.mean([r['replay_speed'] for r in strong])),2) if strong else None,
                logged_zero_speed_frames=sum(r['logged_speed']==0 for r in rows),
                replay_zero_speed_frames=sum(r['replay_speed']==0 for r in rows),
                warning='Fixed-frame offline comparison only; no physical lap or motor response verified.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--out',type=Path,default=Path('output/physical-replay'))
    parser.add_argument('--algorithm',choices=['pursuit','pd','mpc','visual'])
    args=parser.parse_args()
    rows=replay(args.folder,args.algorithm)
    args.out.mkdir(parents=True,exist_ok=True)
    with (args.out/'commands-comparison.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary=report(rows)
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
