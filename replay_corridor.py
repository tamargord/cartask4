"""Evaluate logged FPV observations offline. No motor connection."""
import csv,sys
from pathlib import Path
import cv2
from rc_race import Pilot,settings,model_for

def replay(folder):
    cfg=settings(True,'mpc')
    pilot=Pilot(cfg,model_for(True))
    cap=cv2.VideoCapture(str(folder/'fpv.mp4'))
    if not cap.isOpened():
        raise ValueError(folder)
    frames=lost=blocked=0
    with (folder/'commands.csv').open() as f:
        for row in csv.DictReader(f):
            ok,frame=cap.read()
            if not ok:break
            stamp=float(row['capture_monotonic'])
            if pilot.last is not None and stamp-pilot.last>cfg.timeout:
                pilot=Pilot(cfg,model_for(True))
            cmd=pilot.update(frame,stamp)
            frames+=1
            if not cmd.speed:
                if cmd.lane is None or cmd.lane.clearance<=0 or cmd.lane.confidence<cfg.threshold:
                    lost+=1
                else:
                    blocked+=1
    cap.release()
    print(folder.name,frames,'frames,',lost,'tracking stops,',blocked,'planner stops')

if __name__=='__main__':
    for folder in sys.argv[1:]:
        replay(Path(folder))
