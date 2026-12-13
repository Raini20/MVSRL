"""Versuchsablauf und Aufzeichnung für die Evaluierung (gemeinsam für IBVS und PBVS).

Ein Durchlauf:
    Startpose anfahren (vs_sim.motion.RobotMover, Versuchsaufbau der FH)
    -> Verstärkung des Reglers setzen (ROS-Parameter gain)
    -> Regler über /<regler>/enable freigeben
    -> /<regler>/state und die Ground Truth aufzeichnen, bis der Regler einen Endzustand
       meldet oder die Zeit abläuft
    -> Regler sperren -> eine CSV-Datei pro Durchlauf speichern

Die Ground Truth der Simulation wird nur hier verwendet (Startpose anfahren, Auswertung).
Die Regler-Nodes abonnieren keine Ground-Truth-Topics.

Während eines Durchlaufs wird die echte Kamerabahn als nav_msgs/Path auf /vs/trajectory
veröffentlicht (Frame world, in RViz als Path-Display anzeigen).

    ros2 run vs_common run_experiment --controller pbvs --start 3 --gain 2.0
    ros2 run vs_common run_experiment --controller both --start 3   # IBVS, dann PBVS

Erwartet von jedem Regler-Node (Name pbvs bzw. ibvs):
    Dienst  /<regler>/enable   std_srvs/SetBool
    Topic   /<regler>/state    Format aus vs_common.state
    Parameter gain
"""

import argparse
import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool

from vs_common.state import FIELDS, parse_state_msg

# --- PARAMETER ---
TARGET = "feature"                  # Zielobjekt der Simulation (texturierte Tafel)
CONTROLLERS = ("pbvs", "ibvs")
FINAL_STATES = {"CONVERGED", "STOPPED_LOST", "STOPPED_SAFETY"}
default_timeout = 60.0              # s Simulationszeit, danach Abbruch (TIMEOUT)
no_data_timeout = 10.0              # s Wanduhr ohne Daten vom Regler, danach Abbruch (NO_DATA)

# data/ im Repo ist im Container als ~/vs_data eingebunden
RESULTS_DIR = os.path.join(os.path.expanduser("~/vs_data"), "results", "runs")

# Ground Truth pro Zeile:
#   gt_x ... gt_qw  Kamerapose im Tafel-KS (/ground_truth/camera_in_target), m und Quaternion
#   gt_ex ... gt_er /ground_truth/pose_error: Fehler zur Sollpose im Soll-Kamera-KS, m und rad
GT_POSE_FIELDS = ["gt_x", "gt_y", "gt_z", "gt_qx", "gt_qy", "gt_qz", "gt_qw"]
GT_ERROR_FIELDS = ["gt_ex", "gt_ey", "gt_ez", "gt_rx", "gt_ry", "gt_rz", "gt_et", "gt_er"]

CSV_FIELDS = ["t_run"] + FIELDS + GT_POSE_FIELDS + GT_ERROR_FIELDS


def pose_to_list(pose):
    p, o = pose.position, pose.orientation
    return [p.x, p.y, p.z, o.x, o.y, o.z, o.w]


class Experiment(Node):
    def __init__(self, results_dir=RESULTS_DIR):
        super().__init__("vs_experiment",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])

        self.results_dir = results_dir   # Ordner für die CSV-Dateien der Durchläufe
        self.recording = False
        self.controller = None
        self.rows = []
        self.t0 = None
        self.last_state = None

        # Letzte Ground-Truth-Werte, werden jeder Zeile des Reglers zugeordnet
        self.gt_pose = None      # Kamera im Tafel-KS
        self.gt_error = None
        self.gt_world = None     # Kamera im Welt-KS, für den Pfad in RViz

        self.enable_clients = {}
        self.param_clients = {}
        for controller in CONTROLLERS:
            self.create_subscription(Float64MultiArray, f"/{controller}/state",
                                     lambda msg, c=controller: self.on_state(c, msg), 50)
            self.enable_clients[controller] = self.create_client(SetBool, f"/{controller}/enable")
            self.param_clients[controller] = self.create_client(
                SetParameters, f"/{controller}/set_parameters")

        self.create_subscription(
            PoseStamped, "/ground_truth/camera_in_target", self.on_gt_pose, 10)
        self.create_subscription(
            Float64MultiArray, "/ground_truth/pose_error", self.on_gt_error, 10)
        self.create_subscription(PoseStamped, "/ground_truth/camera_pose", self.on_gt_world, 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, "/vs/trajectory", latched)
        self.path = Path()
        self.path.header.frame_id = "world"

    # ------------------------------------------------------------------ Eingänge
    def on_gt_pose(self, msg):
        self.gt_pose = pose_to_list(msg.pose)

    def on_gt_error(self, msg):
        self.gt_error = list(msg.data)

    def on_gt_world(self, msg):
        self.gt_world = msg

    def on_state(self, controller, msg):
        """Eine Zeile pro Kamerabild des aktiven Reglers, ergänzt um die Ground Truth."""
        if not self.recording or controller != self.controller:
            return
        values = parse_state_msg(msg)
        if self.t0 is None:
            self.t0 = values["t"]

        row = {name: values.get(name, math.nan) for name in FIELDS}
        row["t_run"] = values["t"] - self.t0
        row.update(zip(GT_POSE_FIELDS, self.gt_pose or [math.nan] * len(GT_POSE_FIELDS)))
        row.update(zip(GT_ERROR_FIELDS, self.gt_error or [math.nan] * len(GT_ERROR_FIELDS)))
        self.rows.append(row)
        self.last_state = values["state_name"]

        if self.gt_world is not None:
            self.path.poses.append(self.gt_world)
            self.path.header.stamp = self.gt_world.header.stamp
            self.path_pub.publish(self.path)

    # ------------------------------------------------------------------ Dienste
    def call(self, client, request, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"Dienst {client.srv_name} nicht erreichbar (läuft der Regler?)")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"Keine Antwort von {client.srv_name}")
        return future.result()

    def set_enabled(self, controller, enabled):
        response = self.call(self.enable_clients[controller], SetBool.Request(data=enabled))
        if not response.success:
            raise RuntimeError(f"/{controller}/enable {enabled}: {response.message}")

    def disable_all(self):
        """Alle laufenden Regler sperren, damit nur der gewünschte den Roboter steuert."""
        for controller, client in self.enable_clients.items():
            if client.wait_for_service(timeout_sec=0.5):
                self.set_enabled(controller, False)

    def set_gain(self, controller, gain):
        value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(gain))
        request = SetParameters.Request(parameters=[ParameterMsg(name="gain", value=value)])
        result = self.call(self.param_clients[controller], request).results[0]
        if not result.successful:
            raise RuntimeError(f"gain für {controller} nicht gesetzt: {result.reason}")

    # ------------------------------------------------------------------ Durchlauf
    @staticmethod
    def resync_trajectory_controller(mover):
        """
        Trajektorien-Controller einmal ein- und ausschalten, bevor er den Roboter fährt.

        Nach einer Regelung im Geschwindigkeitsmodus steht in ihm noch der alte Sollwert. Die
        erste Bahn danach läuft sonst weit am Ziel vorbei (path tolerance violation).

        :param mover: vs_sim.motion.RobotMover
        """
        mover.trajectory_mode()
        mover.sleep(0.5)
        mover.velocity_mode()
        mover.sleep(0.5)

    def run(self, mover, controller, start, gain, timeout=default_timeout):
        """
        Führt einen Durchlauf aus und speichert ihn als CSV.

        :param mover: vs_sim.motion.RobotMover
        :param controller: "pbvs" oder "ibvs"
        :param start: Startkonfiguration, Nummer 1-8 oder Name
        :param gain: Verstärkung λ in 1/s
        :param timeout: maximale Dauer in Simulationszeit [s]
        :return: dict mit outcome, start_name, csv_path, rows
        """
        self.disable_all()
        self.resync_trajectory_controller(mover)
        _, start_name = mover.go_to(TARGET, start=start)
        self.set_gain(controller, gain)

        self.rows = []
        self.t0 = None
        self.last_state = None
        self.controller = controller
        self.path.poses = []
        self.recording = True
        self.set_enabled(controller, True)
        self.get_logger().info(f"Durchlauf {controller} / {start_name} / gain {gain} gestartet")

        last_count = 0
        last_progress = time.monotonic()
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.last_state in FINAL_STATES:
                outcome = self.last_state
                break
            if self.rows and self.rows[-1]["t_run"] > timeout:
                outcome = "TIMEOUT"
                break
            if len(self.rows) != last_count:
                last_count = len(self.rows)
                last_progress = time.monotonic()
            elif time.monotonic() - last_progress > no_data_timeout:
                outcome = "NO_DATA"
                break

        self.recording = False
        self.set_enabled(controller, False)

        csv_path = self.save(controller, start_name, gain)
        self.get_logger().info(
            f"Durchlauf beendet: {outcome}, {len(self.rows)} Bilder, {csv_path}")
        return {"outcome": outcome, "start_name": start_name, "csv_path": csv_path,
                "rows": self.rows}

    def save(self, controller, start_name, gain):
        os.makedirs(self.results_dir, exist_ok=True)
        path = os.path.join(self.results_dir, f"{controller}_{start_name}_gain{gain:.2f}.csv")
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self.rows)
        return path


def print_summary(result):
    """Kurze Zusammenfassung eines Durchlaufs im Terminal."""
    rows = result["rows"]
    print(f"\nErgebnis: {result['outcome']}")
    if not rows:
        print("  keine Daten aufgezeichnet")
        return
    last = rows[-1]
    print(f"  Dauer (Simulationszeit): {last['t_run']:.1f} s, {len(rows)} Bilder")
    print(f"  Endfehler Ground Truth:  {last['gt_et'] * 1000:.2f} mm, "
          f"{math.degrees(last['gt_er']):.2f} Grad")
    translation = math.sqrt(sum(last[key] ** 2 for key in ("e_tx", "e_ty", "e_tz")))
    rotation = math.degrees(math.sqrt(sum(last[key] ** 2 for key in ("e_rx", "e_ry", "e_rz"))))
    if not math.isnan(translation):     # nur PBVS schätzt einen Posenfehler
        print(f"  Endfehler geschätzt:     {translation:.2f} mm, {rotation:.2f} Grad")
    print(f"  Merkmalsfehler:          {last['feature_error_px']:.2f} px")
    print(f"  CSV: {result['csv_path']}")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Einen Durchlauf ausführen und aufzeichnen.")
    ap.add_argument("--controller", choices=CONTROLLERS + ("both",), default="pbvs")
    ap.add_argument("--start", default="1",
                    help="Startkonfiguration 1-8 oder Name, z. B. S3_combined")
    ap.add_argument("--gain", type=float, default=2.0)
    ap.add_argument("--timeout", type=float, default=default_timeout, help="s Simulationszeit")
    ap.add_argument("--output", default=RESULTS_DIR, help="Ordner für die CSV-Datei")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(
        argv if argv is not None else sys.argv)[1:])

    from vs_sim.motion import RobotMover

    rclpy.init()
    mover = RobotMover("vs_experiment_mover")
    experiment = Experiment(args.output)
    controllers = ["ibvs", "pbvs"] if args.controller == "both" else [args.controller]
    try:
        for controller in controllers:
            result = experiment.run(mover, controller, args.start, args.gain, args.timeout)
            print_summary(result)
    except ExternalShutdownException:
        pass    # Launch wird beendet, die Regler-Nodes enden mit
    except (KeyboardInterrupt, RuntimeError) as e:
        experiment.get_logger().error(str(e) or "abgebrochen")
        experiment.disable_all()
    finally:
        experiment.destroy_node()
        mover.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
