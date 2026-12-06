"""Prüft den Sollzustand aus dem Referenzbild (ohne Simulation).

    cd /ws/student/src/vs_common && python3 -m pytest test/test_reference.py

Erwartung: genug eindeutige SIFT-Merkmale auf der Tafel, 3D-Punkte innerhalb
der Tafel (200 x 150 mm) und eine Referenzpose mit der Kamera ca. 300 mm
senkrecht über der Tafelmitte (Sollpose der Simulation).
"""

from pathlib import Path

import cv2
import numpy as np

from vs_common.features import create_matcher, create_sift
from vs_common.pose_estimation import estimate_pose
from vs_common.reference import create_reference, load_or_click_corners

CONFIG = Path(__file__).resolve().parent.parent / "config"
K = np.array([[554.25, 0.0, 320.0], [0.0, 554.25, 240.0], [0.0, 0.0, 1.0]])  # /camera/camera_info
D = np.zeros(5)


def build_reference():
    image = cv2.imread(str(CONFIG / "feature_reference.png"))
    corners = load_or_click_corners(image, CONFIG / "feature_corners.yaml")
    sift = create_sift()
    return image, sift, create_reference(image, corners, K, D, sift)


def test_reference_features():
    _, _, reference = build_reference()
    points = reference["object_points"]
    assert len(points) > 200
    assert points[:, 0].min() >= 0.0 and points[:, 0].max() <= 200.0
    assert points[:, 1].min() >= 0.0 and points[:, 1].max() <= 150.0


def test_reference_pose():
    image, sift, reference = build_reference()
    pose = estimate_pose(image, reference, sift, create_matcher(), K, D)
    assert pose["reliable"]

    R, _ = cv2.Rodrigues(pose["rvec"])
    camera_in_object = -R.T @ pose["tvec"].ravel()  # mm
    assert np.allclose(camera_in_object, [100.0, 75.0, -300.0], atol=5.0)
