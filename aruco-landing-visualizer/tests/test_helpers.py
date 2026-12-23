import tempfile
import unittest
from pathlib import Path

import numpy as np

from aruco_landing_visualizer import (
    load_calibration,
    marker_center,
    parse_source,
    translation_range,
)


class MarkerGeometryTests(unittest.TestCase):
    def test_marker_center_is_mean_of_four_corners(self):
        corners = np.array([[[10, 20], [30, 20], [30, 40], [10, 40]]])
        np.testing.assert_allclose(marker_center(corners), [20.0, 30.0])

    def test_marker_center_rejects_wrong_corner_count(self):
        with self.assertRaises(ValueError):
            marker_center(np.zeros((3, 2)))

    def test_marker_center_rejects_non_finite_values(self):
        corners = np.array([[0, 0], [1, 0], [1, 1], [np.nan, 1]])
        with self.assertRaises(ValueError):
            marker_center(corners)

    def test_translation_range_uses_euclidean_norm(self):
        self.assertAlmostEqual(translation_range([3, 4, 12]), 13.0)

    def test_translation_range_rejects_wrong_dimension(self):
        with self.assertRaises(ValueError):
            translation_range([1, 2])

    def test_translation_range_rejects_non_finite_values(self):
        with self.assertRaises(ValueError):
            translation_range([1, np.inf, 3])


class InputAndCalibrationTests(unittest.TestCase):
    def test_parse_source_recognizes_camera_index(self):
        self.assertEqual(parse_source("2"), 2)

    def test_parse_source_keeps_video_path(self):
        self.assertEqual(parse_source("./clip.mp4"), "./clip.mp4")

    def test_load_calibration_round_trip(self):
        matrix = np.array([[800.0, 0.0, 320.0],
                           [0.0, 800.0, 240.0],
                           [0.0, 0.0, 1.0]])
        distortion = np.zeros(5)
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "camera.npz"
            np.savez(path, camera_matrix=matrix, dist_coeffs=distortion)
            loaded_matrix, loaded_distortion = load_calibration(path)
        np.testing.assert_allclose(loaded_matrix, matrix)
        np.testing.assert_allclose(loaded_distortion, distortion)

    def test_load_calibration_rejects_missing_arrays(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "invalid.npz"
            np.savez(path, matrix=np.eye(3))
            with self.assertRaises(ValueError):
                load_calibration(path)

    def test_load_calibration_rejects_non_positive_focal_length(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "invalid.npz"
            matrix = np.eye(3)
            matrix[0, 0] = 0
            np.savez(path, camera_matrix=matrix, dist_coeffs=np.zeros(5))
            with self.assertRaises(ValueError):
                load_calibration(path)


if __name__ == "__main__":
    unittest.main()
