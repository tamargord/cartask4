import unittest
import numpy as np
from simulator import Camera, Car, FPS, SUBSTEPS
from paper_track import PaperTrack, PaperController


class PaperLap(unittest.TestCase):
    def test_blank_stops(self):
        self.assertEqual(PaperController().update(np.full((360,640,3),220,np.uint8)), ([],50,0))

    def test_clockwise(self):
        track = PaperTrack()
        car = Car(*track.pose(False))
        camera = Camera(track)
        control = PaperController()
        position = distance = 0
        for _ in range(60 * FPS):
            path, wheel, speed = control.update(camera.render(car))
            self.assertTrue(path)
            for _ in range(SUBSTEPS):
                car.step(wheel, speed, 1/(FPS*SUBSTEPS))
                self.assertGreater(track.clearance(car.x,car.y),0)
            current,_ = track.coordinates(car.x,car.y)
            distance += (current-position+track.length/2)%track.length-track.length/2
            position = current
            if distance >= track.length:
                return
        self.fail("No lap in 60 seconds")
