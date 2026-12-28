import unittest
from unittest.mock import patch
import numpy as np
from autonomy import Pilot, Settings, camera_model
from src.web.__main__ import Race
from src.web.sharing import GuestAccess


def road(lines=(-1,0,1),shift=0):
    frame = np.full((360,640,3),185,np.uint8)
    for y in range(214,360):
        for line in lines:
            x = 320+int(1.17*(line+shift)*(y-213))
            if line!=0 or y%34<17:
                frame[y,x-3:x+4]=15
    return frame


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.pilot = Pilot(Settings(algorithm='dashes'),camera_model(True))

    def test_frozen_camera(self):
        frame = road()
        self.assertTrue(self.pilot.update(frame,0).speed)
        for i in range(1,6):
            cmd = self.pilot.update(frame.copy(),i*.04)
        self.assertEqual(cmd.speed,0)
        self.assertEqual(cmd.guidance,'Frozen camera')

    def test_missing_dashes_and_edge(self):
        cmd = self.pilot.update(road((-1,1)),0)
        self.assertIsNotNone(cmd.bird)
        self.assertEqual(cmd.guidance,'Center between edges')
        for i in range(1,16):
            frame = road((-1,0))
            frame[0,0]=i
            cmd = self.pilot.update(frame,i*.04)
            if i==1:
                self.assertTrue(cmd.lane.inferred)
                self.assertGreater(cmd.speed,0)
        self.assertEqual(cmd.speed,0)

    def test_testing_blocks_owner_and_guest(self):
        race = Race(False)
        race.physical = True
        race.data['scanReady'] = True
        guest = GuestAccess(race,True)
        with patch.object(race,'hardware') as motor:
            race.tools('/test',{})
            with self.assertRaises(ValueError):
                race.action('/start','host',None)
            with self.assertRaises(ValueError):
                guest.action('/start','remote',None,{})
            motor.assert_not_called()
            self.assertFalse(race.tools('/exit-test',{})['testing'])

    def test_checkerboard_projection(self):
        from src.web.calibration import Wizard
        from autonomy import Ground
        import cv2 as cv
        w=Wizard()
        self.addCleanup(w.folder.cleanup)
        board=np.uint8((np.indices((7,10)).sum(axis=0)%2)*255)
        board=cv.resize(board,(800,560),interpolation=cv.INTER_NEAREST)
        for i in range(11):
            rng=np.random.default_rng(i)
            rv=rng.uniform(-.45,.45,3) if i<10 else np.array([.8,0.,0.])
            tr=np.r_[rng.uniform(-40,40,2),rng.uniform(330,450)]
            pts=cv.projectPoints(np.float64([[-100,-70,0],[100,-70,0],[100,70,0],[-100,70,0]]),rv,tr,np.float64([[500,0,320],[0,500,180],[0,0,1]]),None)[0]
            H=cv.getPerspectiveTransform(np.float32([[0,0],[800,0],[800,560],[0,560]]),np.float32(pts))
            frame=cv.warpPerspective(board,H,(640,360),borderValue=150)
            frame=cv.cvtColor(frame,cv.COLOR_GRAY2BGR)
            w.capture(frame,dict(square=20,x=-80,z=300,first=80,road=130),.64)
        self.assertLess(w.model['rms_px'],1.2)
        self.assertLess(w.model['max_ground_error_m'],.02)
        Ground(w.model).prepare(frame)
