"""Capture checkerboard poses from the idle camera. The caller holds Race.lock."""
import json
from pathlib import Path
import tempfile
import cv2
import numpy as np
from calibrate_camera import calibrate


class Wizard:
    def __init__(self):
        self.folder = tempfile.TemporaryDirectory()
        self.points = []
        self.model = None

    def capture(self, frame, values, width):
        root = Path(self.folder.name)
        count = len(self.points)
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCornersSB(gray,(9,6))
        if not ok:
            raise ValueError('Show all 9 by 6 inner corners in focus.')
        if count < 10:
            if any(np.abs(corners-old).mean()<6 for old in self.points):
                raise ValueError('Move or tilt the board more before capturing.')
            if not cv2.imwrite(str(root/f'pose{count}.png'),frame):
                raise ValueError('Could not save pose.')
            self.points.append(corners)
            return
        square,x,z,first,road = (float(values[k]) for k in ('square','x','z','first','road'))
        if not np.isfinite([square,x,z,first,road]).all() or min(square,road,first)<=0 or z<=5*square:
            raise ValueError('Check the floor dimensions in mm.')
        # Convert measured millimeters into the lane units used by car.json.
        scale = width/road
        if not .12<=first*scale<=1.5:
            raise ValueError('Check the nearest visible distance and road width.')
        if not cv2.imwrite(str(root/'floor.png'),frame):
            raise ValueError('Could not save floor image.')
        model = calibrate(sorted(root.glob('pose*.png')),root/'floor.png',(9,6),
                          square*scale,(x*scale,z*scale),first*scale)
        if not np.isfinite(model['H']).all() or np.linalg.cond(model['H'])>1e9:
            raise ValueError('Invalid projection. Recapture the floor board.')
        model.update(road_mm=road,units_per_mm=scale,paper_edges=True)
        self.model = model

    def save(self):
        if self.model is None:
            raise ValueError('Capture the floor board first.')
        path = Path('calibration.json')
        if path.exists():
            path.with_suffix('.backup.json').write_bytes(path.read_bytes())
        temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps(self.model,indent=2,allow_nan=False))
        temp.replace(path)
