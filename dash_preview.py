"""Camera-only inspection. No motor socket, network switching or command dispatch."""
import argparse
import cv2 as cv
from autonomy import Pilot
from drive import DEFAULT_CAMERA_URL, open_live_camera
from race_log import draw
from rc_race import settings, model_for


def preview(file=None, headless=False):
    camera = cv.VideoCapture(file) if file else open_live_camera(DEFAULT_CAMERA_URL)
    try:
        if not camera.isOpened():
            raise ValueError('Cannot open camera or recording')
        fps = camera.get(cv.CAP_PROP_FPS)
        fps = fps if 1 <= fps <= 120 else 25
        pilot = Pilot(settings(True,'dashes'),model_for(True))
        count = stops = 0
        while True:
            ok,frame = camera.read()
            if not ok:
                break
            t = count/fps
            cmd = pilot.update(frame,t)
            count += 1
            stops += int(cmd.speed<=0)
            if not headless:
                view = draw(frame,cmd,pilot.detector.ground,t,0,0,fps)
                cv.imshow('Dashes - preview only',view)
                if cv.waitKey(round(1000/fps) if file else 1)&255 in (27,113):
                    break
        print(f'{count} frames, {stops} stop predictions')
    finally:
        camera.release()
        cv.destroyAllWindows()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('file',nargs='?',help='Recorded FPV video. Omit for live preview.')
    parser.add_argument('--headless',action='store_true')
    args = parser.parse_args()
    preview(args.file,args.headless)
