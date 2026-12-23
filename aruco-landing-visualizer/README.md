# ArUco Precision-Landing Visualizer

A small, perception-only companion project for experimenting with the computer-vision
stage of an ArUco-based drone precision-landing workflow. It detects markers from a
webcam or recorded video, labels their IDs, and can estimate marker pose when a camera
calibration file is supplied.

> **Safety boundary:** this application does not connect to a flight controller, arm a
> vehicle, change flight modes, or send MAVLink commands. It is a visual debugging and
> learning tool—not a flight-control or landing-safety system.

## Features

- Live webcam or prerecorded-video input.
- ArUco marker detection using OpenCV's contrib module.
- Marker ID labels and detection count overlay.
- Optional pose axes and translation/range estimates using camera calibration.
- Supports both the newer `ArucoDetector` API and the older `detectMarkers` API.

## Requirements

- Python 3.9+
- A webcam, or a video file for offline testing.
- OpenCV contrib and NumPy (see `requirements.txt`).

## Setup

Create and activate a virtual environment, then install dependencies:

```bash
python -m venv .venv
# Linux / Raspberry Pi
source .venv/bin/activate
# Windows PowerShell: .venv\\Scripts\\Activate.ps1

python -m pip install -r requirements.txt
python -m pip install -e .
```

Editable installation also provides the `aruco-landing-visualizer` and
`aruco-calibrate` command-line entry points.

## Run

Use the default camera (index 0):

```bash
python aruco_landing_visualizer.py
```

Use a video file:

```bash
python aruco_landing_visualizer.py --source ./sample_landing.mp4
```

Specify a different dictionary or physical marker size:

```bash
python aruco_landing_visualizer.py --dictionary DICT_4X4_100 --marker-size-mm 200
```

Press **q** or **Esc** to close the preview.

## Camera calibration and pose estimation

Capture at least 8 chessboard images from different positions, tilts, and distances.
Keep the camera resolution and focus fixed during capture. The board dimensions are
the number of **inner corners**, not the number of squares.

Run the calibration utility (default board: 9 × 6 inner corners):

```bash
python calibrate_camera.py --images "calibration_images/*.jpg" --square-size-mm 25
```

Pose estimation is only enabled when a calibration file is provided. The file must be
an OpenCV `.npz` archive containing:

- `camera_matrix`: a 3×3 camera intrinsic matrix.
- `dist_coeffs`: the camera distortion coefficients.

For example, if your calibration script saved `camera_calibration.npz` with those
array names:

```bash
python aruco_landing_visualizer.py --calibration camera_calibration.npz
```

The marker size must be the measured physical side length in millimetres. The
translation vector and range are consequently reported in millimetres. Use a
calibration captured at the same image resolution and camera configuration as the
video stream; incorrect calibration or marker dimensions produce incorrect pose
estimates.

## Project structure

```text
aruco-landing-visualizer/
├── aruco_landing_visualizer.py
├── calibrate_camera.py
├── requirements.txt
├── LICENSE
├── CONTRIBUTING.md
└── tests/
    └── test_helpers.py
```

## How it works

1. Capture a frame and convert it to grayscale.
2. Detect the configured ArUco dictionary.
3. Draw marker boundaries and annotate each detected ID.
4. If calibration is supplied, estimate each marker's pose and draw its coordinate axes.
5. Display the annotated frame until the user exits or the video ends.

## Tests

Run the hardware-independent unit tests:

```bash
python -m unittest discover -s tests -v
```

GitHub Actions runs the test suite on Python 3.10 and 3.12 for relevant pushes
and pull requests.

## License

The files in this subproject are distributed under the MIT License. See
[`LICENSE`](LICENSE). This subproject's license does not automatically relicense
the older scripts in the parent repository.

## Limitations and next steps

- No flight-controller integration or autonomous control is included.
- Pose accuracy depends on camera calibration, marker size, focus, lighting, and image
  resolution.
- Test with recorded video first, then a stationary camera and printed marker.
- A future extension could add timestamped CSV logging, detection confidence metrics,
  and a replayable evaluation dataset.

## Relationship to the existing scripts

This project is a standalone visualizer inspired by the ArUco detection and camera-pose
work in the repository's earlier drone experiments. It does not replace or modify those
scripts.
