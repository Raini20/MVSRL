"""Robustheitstests: Beleuchtung, Rauschen, Verdeckung, Zielverlust, größerer Abstand.

    ros2 launch vs_common vs.launch.py mode:=robustness      # startet alles Nötige
    ros2 run vs_common robustness --analyze-only             # nur auswerten

Jede Bedingung ist ein Durchlauf pro Regler mit gleicher Startpose und gleicher Verstärkung.
Die Störungen erzeugt der Node disturb im Kamerabild. Ergebnisse in data/results/robustness/:
    <bedingung>/<regler>_<start>_gain<λ>.csv   Aufzeichnung pro Durchlauf
    robustness.csv                             Kennzahlen
    robustness.png                             Diagramm
"""

import argparse
import os
import sys
import tempfile

import numpy as np
import yaml

from vs_common.metrics import compute_metrics, format_table, load_runs, write_csv

# --- PARAMETER ---
test_gain = 0.3                    # λ aller Robustheitsläufe
test_start = "S3_combined"         # Translation und Rotation gemischt
test_timeout = 60.0                # s Simulationszeit
CONTROLLERS = ("pbvs", "ibvs")
RESULTS_DIR = os.path.join(os.path.expanduser("~/vs_data"), "results", "robustness")

# Zusätzliche, weiter entfernte Startposen: [dx, dy, dz, droll, dpitch, dyaw] wie in targets.yaml.
# Der Abstand zur Tafel ist 0.30 m (Sollpose) + dz.
DISTANCE_STARTS = [{"name": "S9_abstand_60cm", "offset": [0.03, -0.02, 0.30, 0.0, 0.0, 15.0]},
                   {"name": "S10_abstand_70cm", "offset": [0.03, -0.02, 0.40, 0.0, 0.0, 15.0]}]

# Name, Beschriftung, Störung (Parameter des Nodes disturb), Startpose
CONDITIONS = [
    ("referenz", "ohne Störung", {}, test_start),
    ("hell_150", "Helligkeit 150 %", {"brightness": 1.5}, test_start),
    ("dunkel_50", "Helligkeit 50 %", {"brightness": 0.5}, test_start),
    ("dunkel_15", "Helligkeit 15 %", {"brightness": 0.15}, test_start),
    ("schatten", "Schattenverlauf bis 20 %", {"shadow": 0.2}, test_start),
    ("rauschen", "Bildrauschen σ = 20", {"noise": 20.0}, test_start),
    ("verdeckt_25", "25 % verdeckt", {"occlusion": 0.25}, test_start),
    ("verdeckt_50", "50 % verdeckt", {"occlusion": 0.5}, test_start),
    ("verdeckt_75", "75 % verdeckt", {"occlusion": 0.75}, test_start),
    ("verlust_kurz", "Bild 0,5 s schwarz", {"blackout_duration": 0.5}, test_start),
    ("verlust_dauer", "Bild dauerhaft schwarz", {"blackout_duration": -1.0}, test_start),
    ("abstand_60", "Start in 60 cm Abstand", {}, DISTANCE_STARTS[0]["name"]),
    ("abstand_70", "Start in 70 cm Abstand", {}, DISTANCE_STARTS[1]["name"]),
]


def write_targets_file():
    """:return: Pfad einer Kopie von targets.yaml (FH) mit den zusätzlichen Startposen"""
    from vs_sim.targets import load_config

    config = load_config()
    config["start_configurations"] += DISTANCE_STARTS
    path = os.path.join(tempfile.gettempdir(), "vs_targets_robustness.yaml")
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(config, f)
    return path


def run_all():
    """Alle Bedingungen mit allen Reglern fahren (Simulation, Regler und disturb laufen)."""
    import rclpy
    from rcl_interfaces.srv import SetParameters
    from rclpy.parameter import Parameter

    from vs_common.disturb import DEFAULTS
    from vs_common.experiment import Experiment
    from vs_sim.motion import RobotMover

    rclpy.init()
    mover = RobotMover("vs_robustness_mover", targets_file=write_targets_file())
    experiment = Experiment()
    disturb = experiment.create_client(SetParameters, "/disturb/set_parameters")
    try:
        for name, label, changes, start in CONDITIONS:
            values = {**DEFAULTS, **changes}
            request = SetParameters.Request(
                parameters=[Parameter(key, value=value).to_parameter_msg()
                            for key, value in values.items()])
            for controller in CONTROLLERS:
                print(f"{label}: {controller} ...")
                experiment.results_dir = os.path.join(RESULTS_DIR, name)
                try:
                    experiment.call(disturb, request)
                    result = experiment.run(mover, controller, start, test_gain, test_timeout)
                    print(f"    -> {result['outcome']}")
                except (RuntimeError, TimeoutError) as e:
                    print(f"    -> Fehler: {e}")
                    experiment.disable_all()
    finally:
        experiment.disable_all()
        experiment.destroy_node()
        mover.destroy_node()
        rclpy.try_shutdown()


def collect(results_dir):
    """:return: eine Zeile mit Kennzahlen pro Bedingung und Regler"""
    table = []
    for name, label, _, _ in CONDITIONS:
        condition_dir = os.path.join(results_dir, name)
        if not os.path.isdir(condition_dir):
            continue
        for run in load_runs(condition_dir):
            row = compute_metrics(run)
            row.update(condition=name, label=label, inliers=np.nan, max_qd_lost=np.nan)
            data = run["data"]
            if data:
                valid = data["pose_valid"] > 0.5
                if valid.any():
                    row["inliers"] = float(np.median(data["num_inliers"][valid]))
                if (~valid).any():
                    # größte Gelenkgeschwindigkeit, die ohne gültige Pose gesendet wurde
                    qd = np.c_[[data[f"qd{i}"][~valid] for i in range(1, 7)]]
                    row["max_qd_lost"] = float(np.max(np.abs(qd)))
            table.append(row)
    return table


def analyze(results_dir):
    table = collect(results_dir)
    if not table:
        print(f"Keine Durchläufe in {results_dir}")
        return
    columns = [
        ("label", "Bedingung", ""), ("controller", "Regler", ""), ("outcome", "Ergebnis", ""),
        ("success", "Erfolg", "d"), ("t_conv", "t [s]", ".1f"),
        ("final_err_mm", "e_t [mm]", ".2f"), ("final_err_deg", "e_r [°]", ".2f"),
        ("inliers", "Inlier", ".0f"), ("lost_frames", "ohne Pose", "d"),
        ("max_qd_lost", "q̇ ohne Pose [rad/s]", ".3f"),
    ]
    fields = ["condition"] + [key for key, _, _ in columns]
    write_csv(os.path.join(results_dir, "robustness.csv"), table, fields)
    print(format_table(table, columns))

    from vs_common import plots
    plots.plot_robustness(table, os.path.join(results_dir, "robustness.png"))
    print(f"\nTabelle und Diagramm in {results_dir}")


def main(argv=None):
    argv = argv if argv is not None else sys.argv
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(argv)
    except ImportError:
        pass   # Auswertung außerhalb von ROS

    ap = argparse.ArgumentParser(description="Robustheitstests von IBVS und PBVS.")
    ap.add_argument("--analyze-only", action="store_true", help="nur auswerten, keine Durchläufe")
    ap.add_argument("--results", default=RESULTS_DIR, help="Ergebnisordner für die Auswertung")
    args = ap.parse_args(argv[1:])

    if not args.analyze_only:
        run_all()
    analyze(args.results)


if __name__ == "__main__":
    main()
