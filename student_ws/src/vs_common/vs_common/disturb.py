"""Störungen im Kamerabild für die Robustheitstests (nur Versuchsaufbau).

    /camera/image_raw -> Störung -> /vs/image_test

Die Regler werden für die Tests mit dem Remapping /camera/image_raw:=/vs/image_test gestartet
(launch/vs.launch.py mode:=robustness), ihr Code bleibt unverändert. Ohne Störung wird das
Bild unverändert weitergegeben.

Parameter (während des Betriebs änderbar):
    brightness         Faktor auf alle Pixel (1.0 = unverändert)
    shadow             Helligkeitsfaktor am rechten Bildrand, linear ab 1.0 am linken Rand
    noise              Standardabweichung von zusätzlichem Rauschen in Grauwerten
    occlusion          Anteil der Tafelbreite (in der Sollpose), den ein grauer Balken verdeckt
    blackout_delay     s nach Regelbeginn, ab dann ist das Bild schwarz
    blackout_duration  s Dauer des schwarzen Bilds, 0 = nie, negativ = dauerhaft
"""

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray

from vs_common.state import parse_state_msg

# --- PARAMETER ---
DEFAULTS = {"brightness": 1.0, "shadow": 1.0, "noise": 0.0, "occlusion": 0.0,
            "blackout_delay": 3.0, "blackout_duration": 0.0}
board_u = (136, 504)     # Tafel im Referenzbild (Sollpose): linke und rechte Kante [px]
board_v = (100, 378)     # obere und untere Kante [px]
occluder_gray = 90       # Grauwert des Verdeckers


class Disturb(Node):
    def __init__(self):
        super().__init__("disturb")
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.add_on_set_parameters_callback(self.on_parameters)

        self.bridge = CvBridge()
        self.rng = np.random.default_rng(0)
        self.servo_start = None   # Zeitstempel des ersten geregelten Bilds [s]

        self.create_subscription(Image, "/camera/image_raw", self.on_image, 1)
        for controller in ("pbvs", "ibvs"):
            self.create_subscription(Float64MultiArray, f"/{controller}/state", self.on_state, 10)
        self.pub = self.create_publisher(Image, "/vs/image_test", 1)

    def on_parameters(self, _parameters):
        """Neue Störung: der Zeitpunkt des Regelbeginns wird neu bestimmt."""
        self.servo_start = None
        return SetParametersResult(successful=True)

    def on_state(self, msg):
        values = parse_state_msg(msg)
        if self.servo_start is None and values["state_name"] == "SERVOING":
            self.servo_start = values["t"]

    def blackout(self, t):
        """:param t: Zeitstempel des Bilds [s]; :return: True, wenn das Bild schwarz sein soll"""
        duration = self.get_parameter("blackout_duration").value
        if duration == 0.0 or self.servo_start is None:
            return False
        since = t - self.servo_start - self.get_parameter("blackout_delay").value
        return since >= 0.0 and (duration < 0.0 or since < duration)

    def disturb(self, image):
        """:param image: Kamerabild (BGR); :return: gestörtes Bild (BGR)"""
        result = image.astype(np.float32) * self.get_parameter("brightness").value

        shadow = self.get_parameter("shadow").value
        if shadow != 1.0:
            result *= np.linspace(1.0, shadow, image.shape[1], dtype=np.float32)[None, :, None]

        noise = self.get_parameter("noise").value
        if noise > 0.0:
            result += self.rng.normal(0.0, noise, image.shape)

        occlusion = self.get_parameter("occlusion").value
        if occlusion > 0.0:
            right = board_u[0] + int(occlusion * (board_u[1] - board_u[0]))
            result[board_v[0]:board_v[1], board_u[0]:right] = occluder_gray

        return np.clip(result, 0, 255).astype(np.uint8)

    def on_image(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        if self.blackout(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9):
            image = np.zeros_like(image)
        else:
            image = self.disturb(image)
        self.pub.publish(self.bridge.cv2_to_imgmsg(image, "bgr8", header=msg.header))


def main():
    rclpy.init()
    node = Disturb()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
