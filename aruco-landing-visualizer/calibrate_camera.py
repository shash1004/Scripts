#!/usr/bin/env python3
"""Calibrate a camera from chessboard images and save an OpenCV .npz file."""

from __future__ import annotations

import argparse
import glob
from pathlib import Path

import cv2
import numpy as np


def calibrate(
    image_pattern: str,
    board_columns: int,
    board_rows: int,
    square_size_mm: float,
    output_path: Path,
    minimum_views: int = 5,
) -> tuple[np.ndarray, np.ndarray, int]:
    """Calibrate from matching chessboard images; return K, distortion, used count."""
    if board_columns < 2 or board_rows < 2:
        raise ValueError("Chessboard dimensions must each be at least 2")
    if square_size_mm <= 0:
        raise ValueError("Square size must be greater than zero")
    if minimum_views < 3:
        raise ValueError("At least three calibration views are required")

    object_template = np.zeros((board_columns * board_rows, 3), np.float32)
    object_template[:, :2] = (
        np.mgrid[0:board_columns, 0:board_rows].T.reshape(-1, 2)
        * square_size_mm
    )

    object_points = []
    image_points = []
    image_size = None
    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001,
    )

    files = sorted(glob.glob(image_pattern))
    if not files:
        raise FileNotFoundError(f"No images matched: {image_pattern}")

    for filename in files:
        image = cv2.imread(filename)
        if image is None:
            print(f"Skipping unreadable image: {filename}")
            continue

        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        current_size = (gray.shape[1], gray.shape[0])
        if image_size is None:
            image_size = current_size
        elif current_size != image_size:
            print(f"Skipping image with different dimensions: {filename}")
            continue

        found, corners = cv2.findChessboardCorners(
            gray, (board_columns, board_rows), None
        )
        if not found:
            print(f"No chessboard found: {filename}")
            continue

        refined = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1), criteria
        )
        object_points.append(object_template.copy())
        image_points.append(refined)
        print(f"Accepted: {filename}")

    if len(object_points) < minimum_views:
        raise RuntimeError(
            f"Need at least {minimum_views} usable views; found {len(object_points)}"
        )

    _rms, camera_matrix, dist_coeffs, _rvecs, _tvecs = cv2.calibrateCamera(
        object_points, image_points, image_size, None, None
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(
        str(output_path),
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        image_width=image_size[0],
        image_height=image_size[1],
        square_size_mm=square_size_mm,
        board_columns=board_columns,
        board_rows=board_rows,
    )
    return camera_matrix, dist_coeffs, len(object_points)


def make_parser():
    parser = argparse.ArgumentParser(
        description="Calibrate a camera from a set of chessboard images."
    )
    parser.add_argument(
        "--images",
        default="calibration_images/*.jpg",
        help="Glob pattern for calibration images.",
    )
    parser.add_argument("--board-columns", type=int, default=9)
    parser.add_argument("--board-rows", type=int, default=6)
    parser.add_argument(
        "--square-size-mm",
        type=float,
        required=True,
        help="Measured side length of one inner chessboard square in millimetres.",
    )
    parser.add_argument(
        "--output",
        default="camera_calibration.npz",
        help="Output calibration archive.",
    )
    parser.add_argument("--minimum-views", type=int, default=8)
    return parser


def main():
    args = make_parser().parse_args()
    try:
        matrix, distortion, used = calibrate(
            args.images,
            args.board_columns,
            args.board_rows,
            args.square_size_mm,
            Path(args.output),
            args.minimum_views,
        )
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        raise SystemExit(f"Calibration failed: {exc}") from exc

    print(f"Calibration complete using {used} images.")
    print("Camera matrix:\n", matrix)
    print("Distortion coefficients:\n", distortion)
    print(f"Saved to: {args.output}")


if __name__ == "__main__":
    main()
