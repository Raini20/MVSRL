"""Ein Fenster mit zwei Kamerabildern untereinander (für Demo und Video).

    ros2 run vs_common viewer --ros-args -p topics:="['/ibvs/debug_image','/pbvs/debug_image']"

Das Bild eines Reglers bleibt nach seinem Durchlauf stehen (Endzustand), so lassen sich beide
Regler nebeneinander vergleichen. Fenster schließen oder q beendet den Node.
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray

from vs_common.state import parse_state_msg

# --- PARAMETER ---
WINDOW = "Visual Servoing"
window_position = (1110, 0)   # px, rechts neben dem Gazebo-Fenster
pane_size = (600, 450)        # px, Breite und Höhe eines Bilds
FINAL_STATES = {"CONVERGED", "STOPPED_LOST", "STOPPED_SAFETY"}
TITLES = {"/camera/image_raw": "Kamera", "/ibvs/debug_image": "IBVS",
          "/pbvs/debug_image": "PBVS"}


class Viewer(Node):
    def __init__(self):
        super().__init__("vs_viewer")
        self.topics = self.declare_parameter("topics", ["/camera/image_raw"]).value
        self.bridge = CvBridge()
        width, height = pane_size
        self.panes = {}
        self.image_subs = {}    # Topic -> Abo, wird gelöst, wenn der Regler fertig ist

        for topic in self.topics:
            self.panes[topic] = np.full((height, width, 3), 60, np.uint8)
            cv2.putText(self.panes[topic], f"{TITLES.get(topic, topic)}: wartet",
                        (width // 2 - 100, height // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (220, 220, 220), 2)
            self.image_subs[topic] = self.create_subscription(
                Image, topic, lambda msg, t=topic: self.on_image(t, msg), 1)
            if topic.endswith("/debug_image"):
                state_topic = topic.replace("/debug_image", "/state")
                self.create_subscription(Float64MultiArray, state_topic,
                                         lambda msg, t=topic: self.on_state(t, msg), 10)

        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)  # ohne Leiste
        cv2.moveWindow(WINDOW, *window_position)
        self.create_timer(1 / 30, self.show)

    def on_image(self, topic, msg):
        image = cv2.resize(self.bridge.imgmsg_to_cv2(msg, "bgr8"), pane_size)
        title = TITLES.get(topic, topic)
        corner = (pane_size[0] - 120, 30)
        cv2.putText(image, title, corner, cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
        cv2.putText(image, title, corner, cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        self.panes[topic] = image

    def on_state(self, topic, msg):
        # Bild einfrieren. Ohne Abo rechnet der gesperrte Regler auch kein Debug-Bild mehr und
        # bremst den anderen nicht.
        if parse_state_msg(msg)["state_name"] in FINAL_STATES and topic in self.image_subs:
            self.destroy_subscription(self.image_subs.pop(topic))

    def show(self):
        cv2.imshow(WINDOW, np.vstack([self.panes[t] for t in self.topics]))
        closed = cv2.waitKey(1) == ord("q")
        if closed or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            raise SystemExit


def main():
    rclpy.init()
    node = Viewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
