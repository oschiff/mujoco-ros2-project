"""
Detection-Node (erste Version).

Abonniert die Kamera-Topics der Simulation und loggt alle 2 s, wie viele Nachrichten pro
Topic angekommen sind. Damit wird geprüft, dass der Container die Daten der Simulation
empfängt; die eigentliche Erkennung folgt in späteren Schritten.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped

from cv_bridge import CvBridge
import cv2

from object_detection import color_filter
from object_detection import object_finder

REPORT_PERIOD = 2.0  # s

# Markierungen im Debug-Bild: Farbe (BGR, Weiß) und Radius in Pixeln
MARKER_COLOR = (255, 255, 255)
MARKER_RADIUS = 2


class DetectionNode(Node):

    def __init__(self):
        super().__init__("detection_node")

        # Jeweils die neueste Nachricht pro Topic (None bis zur ersten Nachricht)
        self._rgb = None
        self._depth = None
        self._camera_info = None
        self._extrinsics = None

        # Empfangene Nachrichten pro Topic seit der letzten Ausgabe
        self._counts = {"rgb": 0, "depth": 0, "camera_info": 0, "extrinsics": 0}

        self._bridge = CvBridge()

        # Queue-Tiefe 1: Nur die neueste Nachricht zählt, ältere werden verworfen.
        self.create_subscription(Image, "/mj/camera/rgb", self._on_rgb, 1)
        self.create_subscription(Image, "/mj/camera/depth", self._on_depth, 1)
        self.create_subscription(CameraInfo, "/mj/camera/camera_info", self._on_camera_info, 1)
        self.create_subscription(TransformStamped, "/mj/camera/extrinsics", self._on_extrinsics, 1)

        self.create_timer(REPORT_PERIOD, self._report)
        self.get_logger().info("Waiting for camera data on /mj/camera/...")

    # Callbacks: Nachricht nur speichern und zählen; hier kein Logging (4 x 30 Hz)
    def _on_rgb(self, msg):
        self._rgb = msg
        self._counts["rgb"] += 1

    def _on_depth(self, msg):
        self._depth = msg
        self._counts["depth"] += 1

    def _on_camera_info(self, msg):
        self._camera_info = msg
        self._counts["camera_info"] += 1

    def _on_extrinsics(self, msg):
        self._extrinsics = msg
        self._counts["extrinsics"] += 1

    def _report(self):
        """Loggt die Empfangsraten und speichert Bild und Masken als Debug-Ausgabe."""
        rates = ", ".join(
            f"{name} {count / REPORT_PERIOD:.0f} Hz" for name, count in self._counts.items())
        self.get_logger().info(rates)
        for name in self._counts:
            self._counts[name] = 0

        if self._rgb is None:
            return

        img = self._bridge.imgmsg_to_cv2(self._rgb, desired_encoding="bgr8")
        cv2.imwrite("/tmp/rgb.png", img)

        # Kopie für die Markierungen: img selbst bleibt unverändert, weil die Masken daraus
        # berechnet werden (gelbe Punkte würden sonst die Farberkennung stören)
        debug_img = img.copy()

        for color in ("red", "blue"):
            mask = color_filter.color_mask(img, color)
            cv2.imwrite(f"/tmp/mask_{color}.png", mask)

            objects = object_finder.find_objects(mask)
            centres = [(round(u), round(v)) for u, v, _ in objects]
            self.get_logger().info(f"{color}: {len(objects)} object(s) at {centres}")

            for u, v in centres:
                cv2.circle(debug_img, (u, v), MARKER_RADIUS, MARKER_COLOR, thickness=-1)

        cv2.imwrite("/tmp/objects.png", debug_img)


def main():
    rclpy.init()
    node = DetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
