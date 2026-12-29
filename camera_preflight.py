"""Offline evaluation of raw FPV images; never opens camera or motor sockets."""
import argparse
import json
from pathlib import Path
import cv2
from autonomy import Pilot
from rc_race import alignment_check, model_for, settings
from race_log import draw, draw_unverified_guide


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('images', nargs='+', type=Path)
    p.add_argument('--model', type=Path, help='Optional calibration candidate')
    p.add_argument('--width', type=float, help='Measured track width in metres')
    p.add_argument('--out', type=Path, default=Path('output/preflight'))
    a=p.parse_args()
    cfg=settings(True,overrides={'width':a.width} if a.width is not None else None)
    model=json.loads(a.model.read_text()) if a.model else model_for(True)
    a.out.mkdir(parents=True,exist_ok=True)
    for path in a.images:
        frame=cv2.imread(str(path))
        if frame is None:
            print(json.dumps({'image':str(path),'error':'cannot read image'}))
            continue
        # Each file is a cold start; still frames cannot prove temporal readiness.
        pilot=Pilot(cfg,model)
        cmd=pilot.update(frame,1.)
        lane=cmd.lane
        ready,reason=alignment_check(cmd,cfg)
        print(json.dumps(dict(image=str(path),single_frame_ready=ready,reason=reason,
                              lateral_scale=pilot.detector.lateral_scale,
                              confidence=lane.confidence if lane else None,
                              clearance=lane.clearance if lane else None,
                              error=lane.error if lane else None)))
        rendered=draw(frame,cmd,pilot.detector.ground,0,None,0,0,labels=False)
        if lane is None:
            rendered,_=draw_unverified_guide(frame)
        cv2.imwrite(str(a.out/(path.stem+'-overlay.png')),rendered)


if __name__=='__main__':
    main()
