import csv
import json
import socket
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch, Mock

import cv2
import numpy as np
import drive
from autonomy import Command, Pilot, Detector, Settings, camera_model
from benchmark import simulate, world
from race_log import Recording
from rc_race import motor_bytes, settings, transmit, Gate


class AutonomousTests(unittest.TestCase):
    def test_paper_bend_does_not_swap_outer_stripe_for_dash(self):
        # Samples from the right-hand transition, mirrored for left turns.
        rows = [[-.58,-.10,.29],[-.58,-.09,.35],[-.57,-.03,.41],
                [-.56,.47],[-.55,.09,.54],[-.54,.17,.59],[-.52,.26,.65],
                [-.50,.33,.70],[-.47,.38,.75],[-.45,.45,.81],
                [-.43,.49],[-.40,.56],[-.38,.61],[-.35,.68]]
        for sign in (1,-1):
            pilot = Pilot(Settings(near=1.25,far=1.75),dict(camera_model(True),paper_edges=True))
            observations = [sorted(sign*x for x in row) for row in rows]
            with patch.object(pilot.detector.ground,'stripes',return_value=observations):
                for i in range(15):
                    cmd = pilot.update(None,i/25)
                    self.assertGreater(cmd.speed,0)
                self.assertGreater(sign*cmd.target[0],.12)
                self.assertLessEqual(len(cmd.lane.center),10)

    def test_reverse_bend_unwinds_before_end_of_near_turn(self):
        from autonomy import Lane
        for side in (-1,1):
            pilot = Pilot(Settings(near=1.25,far=1.75,trim=-16),
                          dict(camera_model(True),paper_edges=True))
            z = pilot.detector.ground.z
            x = side*(.24-.0019*(np.arange(len(z))-7)**2)
            points = np.column_stack((x,z))
            lane = Lane(points-[.32,0],points+[.32,0],points,.9,.12,x[0],False)
            with patch.object(pilot.detector,'detect',return_value=lane):
                cmd = pilot.update(None,0.)
                self.assertLess(side*cmd.target[0],0)
                lane.inferred = True
                cmd = pilot.update(None,.04)
                self.assertGreater(side*cmd.target[0],0)

    def test_paper_edge_is_not_an_ink_stripe(self):
        image = np.full((360,640,3),135,np.uint8)
        image[:,480:] = 77
        cv2.line(image,(165,200),(165,359),(30,30,30),6)
        detector = Detector(camera_model(True),settings(True))
        rows = list(detector.ground.stripes(image))
        self.assertTrue(any(rows))
        self.assertFalse(any(x>0 for row in rows for x in row))
        self.assertIsNone(detector.detect(image,0.))

    @classmethod
    def setUpClass(cls):
        _,car,camera = world('practice')
        cls.frame = camera.render(car)

    def test_detector_and_estimate_expiry(self):
        d = Detector(camera_model(),Settings())
        lane = d.detect(self.frame,0.)
        self.assertLess(abs(lane.error),.015)
        single = self.frame.copy()
        single[:,:310] = 220
        self.assertTrue(d.detect(single,.04).inferred)
        self.assertIsNone(d.detect(single,.6))
        self.assertIsNone(d.detect(np.zeros_like(single),.64))

    def test_controller_symmetry_speed_and_rate(self):
        for method in ('pd','pursuit'):
            cfg = Settings(algorithm=method)
            _,car,camera = world('practice',.05)
            f = camera.render(car)
            for sign,frame in ((-1,f),(1,cv2.flip(f,1))):
                pilot = Pilot(cfg,camera_model())
                cmd = pilot.update(frame,0.)
                self.assertGreater(sign*(cmd.wheel-50),0)
                self.assertLessEqual(abs(cmd.wheel-50),cfg.rate*.04)
                self.assertLessEqual(cmd.speed,cfg.acceleration*.04)
                self.assertEqual(pilot.update(frame,.04,.31).speed,0)

    def test_loopback_protocol(self):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as receiver, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sender:
            receiver.bind(('127.0.0.1',0))
            receiver.settimeout(.5)
            with patch.object(drive,'CAR_ADDRESS',receiver.getsockname()):
                drive.send_command(sender)
                self.assertEqual(receiver.recv(32),bytes.fromhex('ca47d500000000006680808000008099'))
                drive.send_command(sender,64,145)
                self.assertEqual(receiver.recv(32),bytes.fromhex('ca47d500000000006640918000005199'))
        self.assertEqual(motor_bytes(Command(),settings(True)),(128,128))
        self.assertEqual(motor_bytes(Command(wheel=100,speed=58),Settings(top=58)),(192,146))
        self.assertEqual(motor_bytes(Command(wheel=100,speed=58),Settings(throttle_max=17)),(192,145))

    @patch('rc_race.sleep')
    @patch('rc_race.socket.socket')
    def test_watchdog_stale_and_eof(self,sock,sleep):
        for event in ((-1,(192,146)),EOFError()):
            sock.reset_mock()
            pipe = Mock()
            pipe.poll.side_effect = [True,False]
            pipe.recv.side_effect = [event]
            transmit(pipe)
            sent = sock.return_value.__enter__.return_value.sendto.call_args_list
            self.assertEqual(len(sent),10)
            self.assertTrue(all(c.args[0]==drive.NEUTRAL_PACKET for c in sent))

    def test_camera_gate_debounce(self):
        gate = Gate()
        image = np.full((360,640,3),255,np.uint8)
        blank = image.copy()
        image[50:170,50:170] = cv2.aruco.generateImageMarker(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),0,120)[:,:,None]
        self.assertIsNone(gate.update(blank,0))
        self.assertEqual(gate.update(image,1),0)
        self.assertEqual(gate.update(image,2),0)
        self.assertEqual(gate.update(image,12),1)
        self.assertEqual(gate.update(image,12.1),1)

    def test_recording_and_faults(self):
        with tempfile.TemporaryDirectory() as folder:
            rec = Recording({},root=folder)
            result = simulate(Settings(),seconds=1,publish=rec,disconnect=.6)
            rec.finish(result)
            self.assertEqual(result['status'],'Communication interrupted')
            with (rec.folder/'commands.csv').open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(float(rows[-1]['speed']),0.)
            self.assertEqual(len(rows),result['frames'])
            for name in ('fpv','overlay'):
                cap = cv2.VideoCapture(str(rec.folder/(name+'.mp4')))
                self.assertEqual(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)),len(rows))
                cap.release()
            self.assertTrue(json.loads((rec.folder/'summary.json').read_text()))
        self.assertEqual(simulate(Settings(camera_delay=.4),seconds=1)['status'],'Video stalled')


    def test_physical_loop_from_fpv_without_motor(self):
        import rc_race
        class Source:
            fps = 25.
            error = None
            @property
            def latest(source):
                return clock[0],self.frame
        frames = Source()
        clock = [20.]
        packets = []
        records = []
        def tick():
            clock[0] += .02
            return clock[0]
        with patch.object(rc_race,'Motor') as motor, patch.object(rc_race,'perf_counter',side_effect=tick):
            motor.return_value.__enter__.return_value.update.side_effect = lambda t,p:packets.append((t,p))
            result = rc_race.physical_race(frames,.8,Settings(),camera_model(),
                                           lambda *args: records.append(args),lambda:False)
        self.assertEqual(result['status'],'Time limit reached')
        self.assertGreater(len(records),15)
        self.assertTrue(all(p==(128,128) for t,p in packets[:10]))
        self.assertTrue(any(p[1]>128 for t,p in packets))
        self.assertIsNone(frames.archive)

    def test_missing_boundaries_do_not_follow_dashes(self):
        image = np.full_like(self.frame,225)
        for y in range(190,359,30):
            cv2.line(image,(320,y),(320,y+15),(0,0,0),6)
        self.assertEqual(Pilot(Settings(),camera_model()).update(image,0.).speed,0)

    def test_calibrated_projection_round_trip(self):
        from autonomy import Ground
        model = camera_model()
        model.update(K=[[175,0,319.5],[0,175,179.5],[0,0,1]],dist=[0,0,0,0,0])
        ground = Ground(model)
        ground.prepare(self.frame)
        points = np.array([[.1,.45],[-.2,.54],[0.,.63]])
        xy = ground.project(points)
        restored = cv2.perspectiveTransform(xy[:,None,:],np.array(model['H']))[:,0,:]
        np.testing.assert_allclose(points,restored,atol=1e-5)

    def test_dashboard_presets(self):
        for name in ['pd','pursuit']:
            self.assertEqual(settings(False,name,True).algorithm,name)
        with self.assertRaises(ValueError):
            settings(True,'pursuit',True)
        with self.assertRaises(ValueError):
            settings(True,overrides={'top':float('nan')})





    def test_long_turn_requires_live_dashed_support(self):
        detector = Detector(camera_model(),Settings())
        side = [(i,.30-.014*i) for i in range(17)]
        observations = [[x] for _,x in side]
        self.assertFalse(detector.confirm_curve(side,-1,observations,.64))
        for i in (2,3,4,9,10):
            observations[i].append(side[i][1]-.45)
        self.assertTrue(detector.confirm_curve(side,-1,observations,.64))
        self.assertFalse(detector.confirm_curve(side[6:],-1,observations,.64))

    def test_narrow_corner(self):
        result = simulate(Settings(),seconds=4,focal=405.)
        self.assertEqual(result['status'],'Time limit reached')
        self.assertGreater(result['clearance_m'],0)
