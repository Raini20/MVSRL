"""Rechenzeiten, Reglerfrequenz und Vergleich der Merkmalsdetektoren.

    ros2 run vs_common timing --capture      # Testbilder aufnehmen (Simulation läuft)
    ros2 run vs_common timing                # auswerten, ohne ROS

Zwei Messungen:
    1. Im Regelkreis: aus den Aufzeichnungen der Evaluierung (runs/*.csv) die Rechenzeit pro
       Bild und der tatsächliche Abstand zweier Regelschritte.
    2. Benchmark: auf je einem Kamerabild pro Startkonfiguration die Zeit für Merkmale,
       Matching und Pose für SIFT, ORB und AKAZE, dazu der Fehler gegen die Ground Truth.

Ergebnisse: timing_loop.csv, timing_detectors.csv, timing.png
"""

import argparse
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from vs_common.metrics import load_runs, write_csv
from vs_common.pose_estimation import estimate_pose
from vs_common.reference import (create_reference, load_or_click_corners, object_height_mm,
                                 object_width_mm)

# --- PARAMETER ---
camera_rate = 30.0          # Hz, Bildrate der Simulation
repetitions = 30            # Wiederholungen pro Bild, gewertet wird der Median
max_pose_error_mm = 10.0    # Pose gilt im Benchmark als brauchbar
K = np.array([[554.25, 0.0, 320.0], [0.0, 554.25, 240.0], [0.0, 0.0, 1.0]])  # camera_info
D = np.zeros(5)

RESULTS_DIR = os.path.join(os.path.expanduser("~/vs_data"), "results")

# Name -> (Detektor, Norm des Matchers)
DETECTORS = {
    "SIFT": (cv2.SIFT_create, cv2.NORM_L2),
    "ORB": (lambda: cv2.ORB_create(nfeatures=1000), cv2.NORM_HAMMING),
    "AKAZE": (cv2.AKAZE_create, cv2.NORM_HAMMING),
}


def capture(frames_dir):
    """Je ein Kamerabild und die echte Kameraposition pro Startkonfiguration speichern."""
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from rclpy.wait_for_message import wait_for_message
    from sensor_msgs.msg import Image
    from vs_sim.motion import RobotMover

    rclpy.init()
    mover = RobotMover("vs_timing_mover")
    frames_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    try:
        for start in range(1, 9):
            _, name = mover.go_to("feature", start=start)
            mover.sleep(1.0)
            _, image = wait_for_message(Image, mover, "/camera/image_raw", time_to_wait=10.0)
            _, pose = wait_for_message(PoseStamped, mover, "/ground_truth/camera_in_target",
                                       time_to_wait=10.0)
            cv2.imwrite(str(frames_dir / f"{name}.png"),
                        CvBridge().imgmsg_to_cv2(image, "bgr8"))
            p = pose.pose.position
            rows.append({"start": name, "x_mm": p.x * 1000, "y_mm": p.y * 1000,
                         "z_mm": p.z * 1000})
    finally:
        mover.destroy_node()
        rclpy.try_shutdown()
    write_csv(str(frames_dir / "ground_truth.csv"), rows)


def loop_timing(runs_dir):
    """:return: eine Zeile pro Regler mit Rechenzeit und Reglerfrequenz aus den Läufen"""
    values = {}
    for run in load_runs(runs_dir):
        data = run["data"]
        if data:
            compute, period = values.setdefault(run["controller"], ([], []))
            compute.extend(data["compute_ms"])
            period.extend(np.diff(data["t"]))

    table = []
    for controller, (compute, period) in sorted(values.items()):
        compute, period = np.array(compute), np.array(period)
        table.append({
            "controller": controller,
            "frames": len(compute),
            "compute_ms_median": float(np.median(compute)),
            "compute_ms_p95": float(np.percentile(compute, 95)),
            "rate_hz_mean": float(1.0 / np.mean(period)),
            "skipped_share": float(np.mean(period > 1.5 / camera_rate)),
        })
    return table, {c: np.array(v[0]) for c, v in values.items()}


def camera_in_target(pose):
    """:return: Kameraposition im Tafel-KS der Simulation [mm] aus der Pose cTo"""
    R, _ = cv2.Rodrigues(pose["rvec"])
    x, y, z = -R.T @ pose["tvec"].ravel()    # im Objekt-KS: Ursprung Tafelecke, z in die Tafel
    return np.array([x - object_width_mm / 2, object_height_mm / 2 - y, -z])


def milliseconds(function):
    """:return: (Median der Laufzeit [ms], letztes Ergebnis)"""
    times = []
    for _ in range(repetitions):
        start = time.perf_counter()
        result = function()
        times.append((time.perf_counter() - start) * 1000.0)
    return float(np.median(times)), result


def detector_benchmark(frames_dir, reference_image, corners_file):
    """:return: eine Zeile pro Detektor mit Zeiten, Merkmalen, Inliern und Posenfehler"""
    truth = np.loadtxt(frames_dir / "ground_truth.csv", delimiter=",", skiprows=1,
                       usecols=(1, 2, 3))
    names = np.loadtxt(frames_dir / "ground_truth.csv", delimiter=",", skiprows=1,
                       usecols=0, dtype=str)
    corners = load_or_click_corners(reference_image, corners_file)

    table = []
    for label, (create, norm) in DETECTORS.items():
        detector = create()
        matcher = cv2.BFMatcher(norm, crossCheck=True)
        reference = create_reference(reference_image, corners, K, D, detector)
        samples = []
        for name, position in zip(names, truth):
            image = cv2.imread(str(frames_dir / f"{name}.png"))
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            detect_ms, (keypoints, descriptors) = milliseconds(
                lambda: detector.detectAndCompute(gray, None))
            match_ms, _ = milliseconds(
                lambda: matcher.match(reference["descriptors"], descriptors))
            total_ms, pose = milliseconds(
                lambda: estimate_pose(image, reference, detector, matcher, K, D))
            error = float("nan")
            if pose["reliable"]:
                error = float(np.linalg.norm(camera_in_target(pose) - position))
            samples.append((detect_ms, match_ms, max(total_ms - detect_ms - match_ms, 0.0),
                            total_ms, len(keypoints), pose["num_inliers"], error))
        samples = np.array(samples)
        errors = samples[:, 6]
        good = errors < max_pose_error_mm
        mean = samples[:, :6].mean(axis=0)
        table.append({
            "detector": label, "reference_features": len(reference["keypoints"]),
            "detect_ms": mean[0], "match_ms": mean[1], "pose_ms": mean[2], "total_ms": mean[3],
            "keypoints": mean[4], "inliers": mean[5],
            "usable_frames": int(np.sum(good)), "frames": len(samples),
            "error_mm": float(np.mean(errors[good])) if good.any() else float("nan"),
        })
    return table


def main(argv=None):
    argv = argv if argv is not None else sys.argv
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(argv)
    except ImportError:
        pass   # Auswertung außerhalb von ROS

    ap = argparse.ArgumentParser(description="Rechenzeiten und Detektorvergleich.")
    ap.add_argument("--capture", action="store_true", help="Testbilder in der Simulation holen")
    ap.add_argument("--results", default=RESULTS_DIR, help="Ergebnisordner")
    ap.add_argument("--reference",
                    help="Ordner mit feature_reference.png und feature_corners.yaml")
    args = ap.parse_args(argv[1:])

    results = Path(args.results)
    frames_dir = results / "timing" / "frames"
    if args.capture:
        capture(frames_dir)
        return

    if args.reference:
        config = Path(args.reference)
    else:
        from ament_index_python.packages import get_package_share_directory
        config = Path(get_package_share_directory("vs_common")) / "config"

    loop, compute_times = loop_timing(str(results / "runs"))
    detectors = detector_benchmark(frames_dir,
                                   cv2.imread(str(config / "feature_reference.png")),
                                   config / "feature_corners.yaml")
    write_csv(str(results / "timing" / "timing_loop.csv"), loop)
    write_csv(str(results / "timing" / "timing_detectors.csv"), detectors)
    for row in loop + detectors:
        print("  ".join(f"{k}={v:.3g}" if isinstance(v, float) else f"{k}={v}"
                        for k, v in row.items()))

    from vs_common import plots
    plots.plot_timing(detectors, compute_times, 1000.0 / camera_rate,
                      str(results / "timing" / "timing.png"))


if __name__ == "__main__":
    main()
