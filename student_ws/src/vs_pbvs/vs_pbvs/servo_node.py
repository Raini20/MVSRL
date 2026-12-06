"""ROS-2-Node für das positionsbasierte Visual Servoing (PBVS).

Aktueller Stand: Der Node erkennt die Tafel in jedem Kamerabild (SIFT,
Matching gegen das Referenzbild, PnP aus Hausübung 3) und veröffentlicht ein
Kontrollbild mit den markierten Merkmalen auf /servo/debug_image. Es werden
noch keine Geschwindigkeiten gesendet.

    ros2 run vs_pbvs servo_node
    ros2 run rqt_image_view rqt_image_view /servo/debug_image

Mit dem Parameter save_image wird das nächste Kamerabild als PNG gespeichert:

    ros2 param set /servo snapshot_name S1    (optional, sonst Zeitstempel)
    ros2 param set /servo save_image true
"""

import os
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray

from vs_common.features import create_matcher, create_sift
from vs_common.pose_estimation import estimate_pose
from vs_common.reference import create_reference, load_or_click_corners
from vs_common.visualization import draw_features

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]  # order of the velocity command

SNAPSHOT_DIR = "/root/vs_data/snapshots"  # = data/snapshots im Repo
CONFIG_DIR = os.path.join(get_package_share_directory("vs_common"), "config")


class Servo(Node):
    def __init__(self):
        super().__init__("servo", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.declare_parameter("save_image", False)
        self.declare_parameter("snapshot_name", "")

        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.q = None
        self.first_image_logged = False

        # SIFT und Matcher: dieselben Objekte für Referenz- und Kamerabilder
        self.sift = create_sift()
        self.matcher = create_matcher()
        self.reference = None
        self.last_log_time = 0.0

        self.create_subscription(Image, "/camera/image_raw", self.on_image, 1)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, 1)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.cmd = self.create_publisher(Float64MultiArray,
                                         "/forward_velocity_controller/commands", 10)
        self.debug_pub = self.create_publisher(Image, "/servo/debug_image", 1)

    def load_reference(self):
        """Referenzmerkmale aus dem Referenzbild der Tafel (einmal, sobald K bekannt ist)."""
        image = cv2.imread(os.path.join(CONFIG_DIR, "feature_reference.png"))
        corners = load_or_click_corners(image, os.path.join(CONFIG_DIR, "feature_corners.yaml"))
        self.reference = create_reference(image, corners, self.K, self.D, self.sift)
        self.get_logger().info(
            f"Referenz geladen: {len(self.reference['keypoints'])} Merkmale auf der Tafel")

    def on_image(self, msg):
        if self.K is None or self.q is None:
            return  # noch keine Intrinsik oder Gelenkwinkel

        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        if not self.first_image_logged:
            h, w = image.shape[:2]
            self.get_logger().info(f"Image {w}x{h}, fx={self.K[0, 0]:.2f} fy={self.K[1, 1]:.2f} "
                                   f"cx={self.K[0, 2]:.1f} cy={self.K[1, 2]:.1f}")
            self.get_logger().info(f"q = {np.round(self.q, 3).tolist()} rad")
            self.first_image_logged = True

        if self.get_parameter("save_image").value:
            self.save_snapshot(image, msg.header.stamp)

        # --- MERKMALE ERKENNEN UND MARKIEREN ---
        start = time.monotonic()
        pose = estimate_pose(image, self.reference, self.sift, self.matcher, self.K, self.D)
        duration_ms = (time.monotonic() - start) * 1000.0

        overlay = draw_features(image, pose, self.reference, self.K, self.D)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(overlay, "bgr8", header=msg.header))

        # höchstens einmal pro Sekunde ins Terminal schreiben
        if time.monotonic() - self.last_log_time > 1.0:
            self.last_log_time = time.monotonic()
            status = "Pose ok" if pose["reliable"] else f"keine Pose ({pose['reason']})"
            self.get_logger().info(f"Matches {pose['num_matches']}, Inlier {pose['num_inliers']}, "
                                   f"{status}, {duration_ms:.0f} ms")

    def save_snapshot(self, image, stamp):
        """Speichert das Bild als PNG und setzt save_image wieder auf False."""
        name = self.get_parameter("snapshot_name").value or f"{stamp.sec}_{stamp.nanosec:09d}"
        os.makedirs(SNAPSHOT_DIR, exist_ok=True)
        path = os.path.join(SNAPSHOT_DIR, f"{name}.png")
        cv2.imwrite(path, image)
        self.get_logger().info(f"Bild gespeichert: {path}")
        self.set_parameters([Parameter("save_image", value=False)])

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)
            self.D = np.array(msg.d) if len(msg.d) else np.zeros(5)
            self.load_reference()

    def on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        self.q = np.array([pos[j] for j in JOINTS])


def main():
    rclpy.init()
    node = Servo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.cmd.publish(Float64MultiArray(data=[0.0] * 6))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
