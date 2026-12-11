"""ROS-2-Node für das positionsbasierte Visual Servoing (PBVS).

Regelkreis pro Kamerabild:
    Bild -> SIFT + Matching -> Pose cTo (PnP) -> Posefehler gegenüber der Sollpose
    -> v_c (PBVS-Regelgesetz) -> q̇ (Jacobi-Matrix bis zur Kamera) -> Sicherheitsprüfung
    -> /forward_velocity_controller/commands

Die Sollpose wird einmal aus dem Referenzbild geschätzt (gleiche Pose-Schätzung wie
für die Kamerabilder). Die Ground Truth der Simulation wird nicht verwendet.

    ros2 run vs_sim go_to_start --target feature --start 1
    ros2 run vs_pbvs servo_node                                   # startet gesperrt (IDLE)
    ros2 service call /pbvs/enable std_srvs/srv/SetBool "{data: true}"   # Durchlauf starten
    ros2 service call /pbvs/enable std_srvs/srv/SetBool "{data: false}"  # stoppen
    ros2 run vs_pbvs servo_node --ros-args -p autostart:=true -p gain:=0.5
    ros2 run rqt_image_view rqt_image_view /pbvs/debug_image
    ros2 topic echo /pbvs/status
    ros2 topic echo /pbvs/state       # Werte pro Bild für die Aufzeichnung (vs_common/state.py)

Zustände (/pbvs/status):
    WAITING   Referenz bzw. Sollpose noch nicht geladen
    IDLE      gesperrt, sendet nichts (ein anderer Regler darf den Roboter steuern)
    SERVOING  Regelung aktiv
    CONVERGED Sollpose erreicht, STOPPED_LOST Tafel zu lange nicht erkannt,
              STOPPED_SAFETY Gelenkgrenze oder Singularität
In den drei Endzuständen sendet der Node q̇ = 0, bis er mit enable false gesperrt oder mit
enable true für einen neuen Durchlauf freigegeben wird. Es darf immer nur ein Regler
freigegeben sein.

Mit dem Parameter save_image wird das nächste Kamerabild als PNG gespeichert:

    ros2 param set /pbvs snapshot_name S1    (optional, sonst Zeitstempel)
    ros2 param set /pbvs save_image true
"""

import os
import signal
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool

from vs_common.features import create_matcher, create_sift
from vs_common.pose_estimation import estimate_pose
from vs_common.reference import (create_reference, load_or_click_corners, project_board_corners,
                                 save_reference_images)
from vs_common.robot import camera_to_joint_velocity, joint_limit_violation, scale_to_limit
from vs_common.state import corners_to_fields, make_state_msg
from vs_common.visualization import draw_features, draw_state
from vs_pbvs.servoing import camera_pose_in_object, compute_velocity, pose_error
from vs_sim.kinematics import Chain

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]  # order of the velocity command

# data/ im Repo ist im Container als ~/vs_data eingebunden, Inhalte bleiben erhalten
DATA_DIR = os.path.expanduser("~/vs_data")
SNAPSHOT_DIR = os.path.join(DATA_DIR, "snapshots")
REFERENCE_CHECK_DIR = os.path.join(DATA_DIR, "reference_check")
CONFIG_DIR = os.path.join(get_package_share_directory("vs_common"), "config")

ZERO = np.zeros(6)


class Servo(Node):
    def __init__(self):
        super().__init__("pbvs", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.declare_parameter("save_image", False)
        self.declare_parameter("snapshot_name", "")

        # --- REGLER ---
        self.declare_parameter("gain", 0.3)               # Verstärkung λ in 1/s
        self.declare_parameter("max_linear_speed", 0.05)  # |v| in m/s
        self.declare_parameter("max_angular_speed", 0.3)  # |ω| in rad/s
        self.declare_parameter("max_joint_speed", 0.5)    # max |q̇_i| in rad/s
        self.declare_parameter("dry_run", False)          # True: nichts an den Roboter senden
        self.declare_parameter("autostart", False)        # True: ohne /pbvs/enable sofort regeln

        # --- SICHERHEIT ---
        self.declare_parameter("lost_timeout", 1.0)        # s ohne Pose bis zum Abbruch
        self.declare_parameter("image_timeout", 1.0)       # s ohne Kamerabild -> q̇ = 0
        self.declare_parameter("joint_limit_margin", 0.1)  # rad Abstand zur Gelenkgrenze
        self.declare_parameter("sigma_min_stop", 0.02)     # Singularität: kleinster Singulärwert

        # --- KONVERGENZ ---
        self.declare_parameter("tol_translation", 2.0)     # mm
        self.declare_parameter("tol_rotation_deg", 0.5)    # Grad
        self.declare_parameter("settle_frames", 10)        # Mittelwert über so viele Bilder

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.q = None
        self.chain = None
        self.first_image_logged = False

        # SIFT und Matcher: dieselben Objekte für Referenz- und Kamerabilder
        self.sift = create_sift()
        self.matcher = create_matcher()
        self.reference = None
        self.R_target = None  # Sollpose der Kamera im Objekt-KS (aus dem Referenzbild)
        self.t_target = None  # in mm

        self.state = "WAITING"
        self.last_log_time = 0.0
        self.reset_run()

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_urdf, latched)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, 1)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, 1)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.cmd = self.create_publisher(Float64MultiArray,
                                         "/forward_velocity_controller/commands", 10)
        self.debug_pub = self.create_publisher(Image, "/pbvs/debug_image", 1)
        self.status_pub = self.create_publisher(String, "/pbvs/status", latched)
        self.state_pub = self.create_publisher(Float64MultiArray, "/pbvs/state", 10)
        self.create_service(SetBool, "/pbvs/enable", self.on_enable)
        self.create_timer(0.1, self.watchdog)

    # ------------------------------------------------------------------ Hilfsfunktionen
    def send(self, qd):
        """Gelenkgeschwindigkeiten senden (im Trockenlauf immer null)."""
        if self.get_parameter("dry_run").value:
            qd = ZERO
        self.cmd.publish(Float64MultiArray(data=[float(v) for v in qd]))

    def set_state(self, state, reason=""):
        if state == self.state:
            return
        self.state = state
        text = f"{state}: {reason}" if reason else state
        self.status_pub.publish(String(data=text))
        if state.startswith("STOPPED"):
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def stopped(self):
        return self.state == "CONVERGED" or self.state.startswith("STOPPED")

    @staticmethod
    def stop_fields():
        """Stellgrößen für /pbvs/state, wenn q̇ = 0 gesendet wird."""
        fields = {name: 0.0 for name in ["vx", "vy", "vz", "wx", "wy", "wz"]}
        fields.update({f"qd{i}": 0.0 for i in range(1, 7)})
        return fields

    def publish_state(self, row):
        """Werte dieses Bilds auf /pbvs/state, mit dem Zustand nach dem Regelschritt."""
        row["state"] = self.state
        self.state_pub.publish(make_state_msg(row))

    # ------------------------------------------------------------------ Durchläufe
    def reset_run(self):
        """Setzt alles zurück, was zu einem einzelnen Durchlauf gehört."""
        self.frame_index = 0
        self.last_image_wall = None   # Wanduhr: erkennt auch eine angehaltene Simulation
        self.lost_since = None        # Simulationszeit, seit der keine Pose mehr vorliegt
        # settle_frames wird bei jedem Durchlauf neu gelesen
        self.recent_errors = deque(maxlen=self.get_parameter("settle_frames").value)

    def start_run(self):
        """Neuer Durchlauf aus der aktuellen Roboterpose."""
        self.reset_run()
        mode = "Trockenlauf, sendet nichts" if self.get_parameter(
            "dry_run").value else "Regelung aktiv"
        self.state = "IDLE"  # damit set_state den Wechsel auch nach einem Endzustand meldet
        self.set_state("SERVOING", f"{mode}, gain = {self.get_parameter('gain').value}")

    def on_enable(self, request, response):
        """/pbvs/enable: true startet einen neuen Durchlauf, false stoppt und sperrt."""
        if request.data:
            if self.R_target is None:
                response.success = False
                response.message = "keine Sollpose (Referenz noch nicht geladen)"
                return response
            self.start_run()
            response.success = True
            response.message = "Durchlauf gestartet"
        else:
            if self.state != "IDLE":
                self.send(ZERO)  # einmal anhalten, danach sendet der Node nichts mehr
            if self.state != "WAITING":
                self.set_state("IDLE", "gesperrt")
            response.success = True
            response.message = "gesperrt"
        return response

    # ------------------------------------------------------------------ Referenz
    def load_reference(self):
        """Referenzmerkmale aus dem Referenzbild der Tafel (einmal, sobald K bekannt ist)."""
        image = cv2.imread(os.path.join(CONFIG_DIR, "feature_reference.png"))
        corners = load_or_click_corners(image, os.path.join(CONFIG_DIR, "feature_corners.yaml"))
        self.reference = create_reference(image, corners, self.K, self.D, self.sift)
        self.get_logger().info(
            f"Referenz geladen: {len(self.reference['keypoints'])} Merkmale auf der Tafel")
        save_reference_images(image, self.reference, REFERENCE_CHECK_DIR)
        self.get_logger().info(f"Kontrollbilder der Referenz in {REFERENCE_CHECK_DIR}")

        # --- SOLLPOSE ---
        # Dieselbe Pose-Schätzung wie für die Kamerabilder, angewendet auf das Referenzbild.
        # Die Ground Truth der Simulation wird dafür nicht verwendet.
        target = estimate_pose(image, self.reference, self.sift, self.matcher, self.K, self.D)
        if not target["reliable"]:
            self.get_logger().error(f"Keine Sollpose aus dem Referenzbild ({target['reason']})")
            return

        R, _ = cv2.Rodrigues(target["rvec"])
        self.R_target, self.t_target = camera_pose_in_object(R, target["tvec"].ravel())
        self.get_logger().info(
            f"Sollpose: Kamera bei {np.round(self.t_target, 1).tolist()} mm im Tafel-KS")

        if self.get_parameter("autostart").value:
            self.start_run()
        else:
            self.set_state("IDLE", "bereit, Start mit /pbvs/enable")

    # ------------------------------------------------------------------ Regelschritt
    def on_image(self, msg):
        if self.K is None or self.q is None or self.chain is None:
            return  # noch keine Intrinsik, Gelenkwinkel oder Kinematik

        self.last_image_wall = time.monotonic()
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        if not self.first_image_logged:
            h, w = image.shape[:2]
            self.get_logger().info(f"Image {w}x{h}, fx={self.K[0, 0]:.2f} fy={self.K[1, 1]:.2f} "
                                   f"cx={self.K[0, 2]:.1f} cy={self.K[1, 2]:.1f}")
            self.get_logger().info(f"q = {np.round(self.q, 3).tolist()} rad")
            self.first_image_logged = True

        if self.get_parameter("save_image").value:
            self.save_snapshot(image, msg.header.stamp)

        if self.state in ("WAITING", "IDLE"):
            return  # keine Sollpose oder gesperrt: nichts senden, ein anderer Regler darf steuern

        if self.stopped():
            self.send(ZERO)  # Controller hält sonst den letzten Befehl
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        # --- ISTPOSE SCHÄTZEN ---
        start = time.monotonic()
        pose = estimate_pose(image, self.reference, self.sift, self.matcher, self.K, self.D)
        duration_ms = (time.monotonic() - start) * 1000.0
        self.frame_index += 1

        # Werte für /pbvs/state, werden unten ergänzt (Zeit = Zeitstempel des Bilds)
        row = {"t": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
               "pose_valid": float(pose["reliable"]),
               "num_matches": pose["num_matches"], "num_inliers": pose["num_inliers"],
               "compute_ms": duration_ms}
        row.update(corners_to_fields(self.reference["corners_px"], "_des"))
        row.update(self.stop_fields())

        # --- KEINE POSE: ANHALTEN, NACH lost_timeout ABBRECHEN ---
        if not pose["reliable"]:
            self.send(ZERO)
            self.recent_errors.clear()
            if self.lost_since is None:
                self.lost_since = now
            elif now - self.lost_since > self.get_parameter("lost_timeout").value:
                self.set_state("STOPPED_LOST", f"Tafel nicht erkannt ({pose['reason']})")
            overlay = draw_features(image, pose, self.reference, self.K, self.D)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(overlay, "bgr8", header=msg.header))
            self.publish_state(row)
            self.log(pose, duration_ms)
            return
        self.lost_since = None

        # --- REGELFEHLER UND KAMERAGESCHWINDIGKEIT (PBVS) ---
        R, _ = cv2.Rodrigues(pose["rvec"])
        R_wc, t_wc = camera_pose_in_object(R, pose["tvec"].ravel())
        translation_error, rotation_error = pose_error(R_wc, t_wc, self.R_target, self.t_target)
        v_c = compute_velocity(R_wc, translation_error, rotation_error,
                               self.get_parameter("gain").value,
                               self.get_parameter("max_linear_speed").value,
                               self.get_parameter("max_angular_speed").value)

        # --- KAMERAGESCHWINDIGKEIT -> GELENKGESCHWINDIGKEITEN ---
        qd, sigma_min = camera_to_joint_velocity(self.chain, self.q, v_c)
        qd = scale_to_limit(qd, self.get_parameter("max_joint_speed").value)

        corners = project_board_corners(pose["rvec"], pose["tvec"], self.K, self.D)
        row.update(corners_to_fields(corners))
        row["feature_error_px"] = float(np.mean(
            np.linalg.norm(corners - self.reference["corners_px"], axis=1)))
        row.update(dict(zip(["e_tx", "e_ty", "e_tz"], translation_error)))
        row.update(dict(zip(["e_rx", "e_ry", "e_rz"], rotation_error)))
        row["sigma_min"] = sigma_min

        overlay = draw_state(image, pose, self.reference, self.K, self.D,
                             translation_error, rotation_error, v_c, self.frame_index)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(overlay, "bgr8", header=msg.header))

        # --- SICHERHEIT ---
        joint = joint_limit_violation(self.chain, self.q, qd,
                                      self.get_parameter("joint_limit_margin").value)
        if joint is not None:
            self.send(ZERO)
            self.set_state("STOPPED_SAFETY", f"Gelenkgrenze {joint}")
            self.publish_state(row)
            return
        if sigma_min < self.get_parameter("sigma_min_stop").value:
            self.send(ZERO)
            self.set_state("STOPPED_SAFETY", f"Singularität (sigma_min = {sigma_min:.3f})")
            self.publish_state(row)
            return

        # --- KONVERGENZ: MITTLERER FEHLER ÜBER settle_frames BILDER ---
        self.recent_errors.append((np.linalg.norm(translation_error),
                                   np.degrees(np.linalg.norm(rotation_error))))
        if len(self.recent_errors) == self.recent_errors.maxlen:
            mean_t, mean_r = np.mean(self.recent_errors, axis=0)
            if (mean_t < self.get_parameter("tol_translation").value
                    and mean_r < self.get_parameter("tol_rotation_deg").value):
                self.send(ZERO)
                self.set_state(
                    "CONVERGED", f"Sollpose erreicht ({mean_t:.1f} mm, {mean_r:.2f} Grad)")
                self.publish_state(row)
                return

        self.send(qd)
        row.update(dict(zip(["vx", "vy", "vz", "wx", "wy", "wz"], v_c)))
        row.update({f"qd{i + 1}": v for i, v in enumerate(qd)})
        self.publish_state(row)
        self.log(pose, duration_ms, translation_error, rotation_error, v_c, qd, sigma_min)

    def watchdog(self):
        """Kommen keine Kamerabilder mehr, sofort anhalten."""
        if self.last_image_wall is None or self.state != "SERVOING":
            return
        if time.monotonic() - self.last_image_wall > self.get_parameter("image_timeout").value:
            self.send(ZERO)
            if time.monotonic() - self.last_log_time > 1.0:
                self.last_log_time = time.monotonic()
                self.get_logger().warn("Keine Kamerabilder, q̇ = 0")

    def log(self, pose, duration_ms, translation_error=None, rotation_error=None,
            v_c=None, qd=None, sigma_min=None):
        """Höchstens einmal pro Sekunde ins Terminal schreiben."""
        if time.monotonic() - self.last_log_time < 1.0:
            return
        self.last_log_time = time.monotonic()
        self.get_logger().info(f"Matches {pose['num_matches']}, Inlier {pose['num_inliers']}, "
                               f"{duration_ms:.0f} ms")
        if not pose["reliable"]:
            self.get_logger().info(f"  keine Pose ({pose['reason']}), q̇ = 0")
            return
        self.get_logger().info(
            f"  |e_t| = {np.linalg.norm(translation_error):.1f} mm, "
            f"|theta| = {np.degrees(np.linalg.norm(rotation_error)):.2f} Grad, "
            f"sigma_min = {sigma_min:.3f}")
        self.get_logger().info(
            f"  v_c = {np.round(v_c[:3], 3).tolist()} m/s, "
            f"w_c = {np.round(v_c[3:], 3).tolist()} rad/s")
        self.get_logger().info(f"  q̇ = {np.round(qd, 3).tolist()} rad/s")

    # ------------------------------------------------------------------ Eingänge
    def save_snapshot(self, image, stamp):
        """Speichert das Bild als PNG und setzt save_image wieder auf False."""
        name = self.get_parameter("snapshot_name").value or f"{stamp.sec}_{stamp.nanosec:09d}"
        os.makedirs(SNAPSHOT_DIR, exist_ok=True)
        path = os.path.join(SNAPSHOT_DIR, f"{name}.png")
        cv2.imwrite(path, image)
        self.get_logger().info(f"Bild gespeichert: {path}")
        self.set_parameters([Parameter("save_image", value=False)])

    def on_urdf(self, msg):
        if self.chain is None:
            self.chain = Chain(msg.data, "world", "camera_optical_frame")
            if self.chain.joint_names != JOINTS:
                self.get_logger().error(f"Unerwartete Gelenkreihenfolge: {self.chain.joint_names}")
                self.chain = None
                return
            self.get_logger().info("Kinematik bis camera_optical_frame "
                                   "aus /robot_description geladen")

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)
            self.D = np.array(msg.d) if len(msg.d) else np.zeros(5)
            self.load_reference()

    def on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        self.q = np.array([pos[j] for j in JOINTS])


def main():
    # Ohne den ROS-Signalhandler bleibt die Verbindung bei Strg+C offen, sodass q̇ = 0 noch ankommt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Strg+C und kill lösen immer KeyboardInterrupt aus, auch wenn der Elternprozess
    # SIGINT ignoriert (Start im Hintergrund)
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, signal.default_int_handler)
    node = Servo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node.state not in ("WAITING", "IDLE"):
            node.cmd.publish(Float64MultiArray(data=[0.0] * 6))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
