"""Zeigt die Kamerabahn als Punktspur im Gazebo-Fenster (Marker nur in der GUI).

Liest die Bahn von /vs/trajectory (vom Versuchsablauf, nur zur Anzeige) und setzt Kugeln über
den Gazebo-Dienst /marker. Die Kamera der Simulation sieht diese Marker nicht, die Regelung
bleibt also unbeeinflusst. Die Bahnen aller Durchläufe bleiben stehen und liegen übereinander:
orange = IBVS, blau = PBVS, große Kugel = Start.
"""

import math

import rclpy
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.marker_pb2 import Marker
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray

from vs_common.state import parse_state_msg

# --- PARAMETER ---
COLORS = {"ibvs": (0.88, 0.47, 0.17), "pbvs": (0.16, 0.44, 0.86)}   # RGB, wie in den Plots
spacing = 0.008          # m, Abstand zweier Kugeln der Spur
diameter = 0.010         # m
start_diameter = 0.025   # m
marker_timeout = 10      # ms, /marker antwortet nie, die Nachricht kommt trotzdem an


class GzTrajectory(Node):
    def __init__(self):
        super().__init__("vs_gz_trajectory")
        self.gz = GzNode()
        self.controller = None     # zuletzt aktiver Regler
        self.length = 0            # Länge der Bahn, wird bei jedem neuen Durchlauf kleiner
        self.last_point = None
        self.count = 0             # fortlaufende Marker-Nummer

        for controller in COLORS:
            self.create_subscription(Float64MultiArray, f"/{controller}/state",
                                     lambda msg, c=controller: self.on_state(c, msg), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, "/vs/trajectory", self.on_path, latched)

    def on_state(self, controller, msg):
        if parse_state_msg(msg)["state_name"] == "SERVOING":
            self.controller = controller

    def on_path(self, msg):
        if not msg.poses or self.controller is None:
            return
        position = msg.poses[-1].pose.position
        point = (position.x, position.y, position.z)

        new_run = self.last_point is None or len(msg.poses) <= self.length
        self.length = len(msg.poses)
        if new_run:
            self.add_sphere(point, start_diameter)
        elif math.dist(point, self.last_point) >= spacing:
            self.add_sphere(point, diameter)

    def add_sphere(self, point, size):
        """
        :param point: Position im Welt-KS [m]
        :param size: Durchmesser [m]
        """
        marker = Marker()
        marker.action = Marker.ADD_MODIFY
        marker.type = Marker.SPHERE
        marker.ns = self.controller
        self.count += 1
        marker.id = self.count
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = point
        marker.scale.x = marker.scale.y = marker.scale.z = size
        for color in (marker.material.ambient, marker.material.diffuse):
            color.r, color.g, color.b = COLORS[self.controller]
            color.a = 1.0
        self.gz.request("/marker", marker, Marker, Empty, marker_timeout)
        self.last_point = point


def main():
    rclpy.init()
    node = GzTrajectory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
