# Autonomous RC racing

The project goal is to steer a mini RC car from its first-person video feed in real time. To pass the assignment, the car must finish one full lap in under 60 seconds without leaving its lane. The race goal is to maximize the number of laps in one minute.

## First milestone

The overlay follows the black dashed centerline on the white practice track. It draws the detected path in yellow and computes steering and speed from the lane position and direction. Wheel 50% is straight, lower values steer left, and higher values steer right. Speed is a forward command. If the detector cannot find a path, the overlay shows “Lane lost” and requests zero speed.

The baseline assumes a forward-facing camera and dark center dashes on a light track. Occlusions, camera tilt, other dark markings, and different track colors can cause misses or incorrect detections. The command values are heuristic and still need calibration in a simulator and on the car.

## Run on Windows

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe overlay.py output/practice-fpv.mp4 --preview
```

The demo uses [course clip 7](https://drive.google.com/file/d/1nLGUVN9DxxVrC6ZrM-OFJNbcCj3yrsXI/view). If the clip is missing from your checkout, download it and save it as `output/practice-fpv.mp4`, or pass the path to any compatible FPV clip. Press Q or Escape to stop the preview. Omit `--preview` to process as fast as possible without opening a window.

The program saves an overlay MP4 and a command CSV in `output/` by default. It writes one row per frame with `time` in seconds, a zero-based `frame` number, and `wheel` and `speed` percentages. The CSV uses source timestamps when available. The exported overlay video uses the source's reported average frame rate.
