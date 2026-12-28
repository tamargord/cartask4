"""Measure availability on archived onboard frames. No motor or simulated pose access."""
import json
from pathlib import Path
import numpy as np
from autonomy import Pilot
from rc_race import model_for, settings


def replay(paths):
    cfg = settings(True)
    result = []
    for path in paths:
        pilot = Pilot(cfg,model_for(True))
        with np.load(path) as data:
            images,rows = data['images'],data['data']
        valid = inferred = gaps = moving = moving_valid = 0
        for frame,(stamp,wheel,speed,elapsed) in zip(images,rows):
            if pilot.last is not None and stamp-pilot.last>cfg.timeout:
                gaps += 1
                pilot = Pilot(cfg,model_for(True))
            cmd = pilot.update(frame,stamp)
            valid += int(cmd.speed>0)
            inferred += int(cmd.lane is not None and cmd.lane.inferred)
            moving += int(speed>0)
            moving_valid += int(speed>0 and cmd.speed>0)
        result.append(dict(file=path.name,frames=len(rows),accepted=valid,inferred=inferred,
                           gaps=gaps,moving=moving,moving_accepted=moving_valid))
    return result


if __name__=='__main__':
    rows = replay(sorted(Path('output').glob('run[0-9]*.npz')))
    if not rows:
        raise SystemExit('No saved runs')
    totals = {key:sum(r[key] for r in rows) for key in rows[0] if key!='file'}
    print(totals)
    Path('output/replay.json').write_text(json.dumps(dict(totals=totals,runs=rows),indent=2))
