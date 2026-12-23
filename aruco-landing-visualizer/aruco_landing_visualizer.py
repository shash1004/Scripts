#!/usr/bin/env python3
"""Visualize ArUco marker detections and optional camera-relative pose.

This tool is perception-only: it reads a camera/video stream and displays marker
geometry. It does not connect to a flight controller or send MAVLink commands.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np


def build_detector(dictionary_name: str):
    """Create an ArUco detector across supported OpenCV contrib APIs."""
    aruco = getattr(cv2, "aruco", None)
    if aruco is None:
        raise RuntimeError(
            "cv2.aruco is unavailable. Install opencv-contrib-python "
            "(see requirements.txt)."
        )

    dictionary_id = getattr(aruco, dictionary_name, None)
    if dictionary_id is None:
        raise ValueError(f"Unknown ArUco dictionary: {dictionary_name}")

    dictionary = aruco.getPredefinedDictionary(dictionary_id)
    if hasattr(aruco, "DetectorParameters"):
        parameters = aruco.DetectorParameters()
    else:  # OpenCV versions before the newer constructor
        parameters = aruco.DetectorParameters_create()

    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(dictionary, parameters)
        detect = detector.detectMarkers
    else:
        detect = lambda image: aruco.detectMarkers(
            image, dictionary, parameters=parameters
        )
    return aruco, detect


def load_calibration(path: Path):
    """Load camera_matrix and dist_coeffs from an OpenCV .npz calibration."""
    if not path.is_file():
        raise FileNotFoundError(f"Calibration file not found: {path}")

    with np.load(str(path)) as data:
        required = {"camera_matrix", "dist_coeffs"}
        missing = required.difference(data.files)
        if missing:
            raise ValueError(
                f"{path} is missing calibration arrays: {', '.join(sorted(missing))}"
            )
        camera_matrix = np.asarray(data["camera_matrix"], dtype=np.float64)
        dist_coeffs = np.asarray(data["dist_coeffs"], dtype=np.float64)

    if camera_matrix.shape != (3, 3):
        raise ValueError("camera_matrix must have shape (3, 3)")
    if not np.isfinite(camera_matrix).all():
        raise ValueError("camera_matrix must contain only finite values")
    if camera_matrix[0, 0] <= 0 or camera_matrix[1, 1] <= 0:
        raise ValueError("camera_matrix focal lengths must be positive")
    if dist_coeffs.size == 0 or not np.isfinite(dist_coeffs).all():
        raise ValueError("dist_coeffs must be non-empty and finite")
    return camera_matrix, dist_coeffs


def parse_source(value: str):
    """Treat a non-negative integer string as a camera index; otherwise use a path."""
    return int(value) if value.isdigit() else value


def marker_center(marker_corners: np.ndarray) -> np.ndarray:
    """Return the pixel centre of one marker's four corners."""
    points = np.asarray(marker_corners, dtype=np.float64).reshape(-1, 2)
    if points.shape != (4, 2):
        raise ValueError("A marker must contain exactly four 2D corners")
    if not np.isfinite(points).all():
        raise ValueError("Marker corners must contain only finite values")
    return points.mean(axis=0)


def translation_range(translation_vector: np.ndarray) -> float:
    """Return Euclidean camera-to-marker range for a 3D translation vector."""
    vector = np.asarray(translation_vector, dtype=np.float64).reshape(-1)
    if vector.size != 3:
        raise ValueError("Translation vector must contain exactly three values")
    if not np.isfinite(vector).all():
        raise ValueError("Translation vector must contain only finite values")
    return float(np.linalg.norm(vector))


def run(args) -> int:
    aruco, detect_markers = build_detector(args.dictionary)
    calibration = None
    if args.calibration:
        calibration = load_calibration(Path(args.calibration))

    capture = cv2.VideoCapture(parse_source(args.source))
    if not capture.isOpened():
        raise RuntimeError(f"Could not open video source: {args.source}")

    marker_size = args.marker_size_mm
    print("ArUco visualizer started. Press q or Esc to quit.")
    if calibration is None:
        print("No calibration loaded: showing detections only (pose disabled).")

    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                if args.source.isdigit():
                    print("Camera frame could not be read.", file=sys.stderr)
                    return 1
                break

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _rejected = detect_markers(gray)

            if ids is not None and len(ids):
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
                flat_ids = ids.flatten().tolist()

                for marker_id, marker_corners in zip(flat_ids, corners):
                    center = marker_center(marker_corners).astype(int)
                    cv2.putText(
                        frame,
                        f"ID {marker_id}",
                        (int(center[0]) + 8, int(center[1]) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (40, 220, 40),
                        2,
                        cv2.LINE_AA,
                    )

                if calibration is not None:
                    camera_matrix, dist_coeffs = calibration
                    rvecs, tvecs, _obj_points = aruco.estimatePoseSingleMarkers(
                        corners, marker_size, camera_matrix, dist_coeffs
                    )
                    for marker_id, rvec, tvec in zip(flat_ids, rvecs, tvecs):
                        cv2.drawFrameAxes(
                            frame,
                            camera_matrix,
                            dist_coeffs,
                            rvec,
                            tvec,
                            marker_size * 0.5,
                        )
                        distance_mm = translation_range(tvec)
                        print(
                            f"marker={marker_id:3d} "
                            f"tvec_mm={tvec.reshape(3).round(1).tolist()} "
                            f"range_mm={distance_mm:.1f}"
                        )

                cv2.putText(
                    frame,
                    f"Markers: {len(flat_ids)}",
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (40, 220, 40),
                    2,
                    cv2.LINE_AA,
                )
            else:
                cv2.putText(
                    frame,
                    "No markers detected",
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 165, 255),
                    2,
                    cv2.LINE_AA,
                )

            cv2.imshow("ArUco Landing Visualizer", frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()

    return 0


def make_parser():
    parser = argparse.ArgumentParser(
        description="Detect ArUco markers from a camera or video file."
    )
    parser.add_argument(
        "--source",
        default="0",
        help="Camera index (default: 0) or path to a video file.",
    )
    parser.add_argument(
        "--dictionary",
        default="DICT_4X4_100",
        help="OpenCV ArUco dictionary (default: DICT_4X4_100).",
    )
    parser.add_argument(
        "--marker-size-mm",
        type=float,
        default=200.0,
        help="Physical marker side length in millimetres (default: 200).",
    )
    parser.add_argument(
        "--calibration",
        help="Optional .npz file with camera_matrix and dist_coeffs arrays.",
    )
    return parser


def main():
    args = make_parser().parse_args()
    if args.marker_size_mm <= 0:
        raise SystemExit("--marker-size-mm must be greater than zero")
    try:
        raise SystemExit(run(args))
    except (RuntimeError, ValueError, FileNotFoundError) as exc:
        raise SystemExit(f"Error: {exc}") from exc


if __name__ == "__main__":
    main()
