"""
Detection-Node (erste Version).

Abonniert die Kamera-Topics der Simulation und loggt alle 2 s, wie viele Nachrichten pro
Topic angekommen sind. Damit wird geprüft, dass der Container die Daten der Simulation
empfängt; die eigentliche Erkennung folgt in späteren Schritten.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped

from cv_bridge import CvBridge
import cv2

from object_detection.color_filter import color_mask
from object_detection.object_finder import find_objects
from object_detection.geometry import pixel_to_camera, quaternion_to_matrix, camera_to_world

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
        """Loggt die Empfangsraten und die Weltpositionen der erkannten Objekte."""
        rates = ", ".join(
            f"{name} {count / REPORT_PERIOD:.0f} Hz" for name, count in self._counts.items())
        self.get_logger().info(rates)
        for name in self._counts:
            self._counts[name] = 0

        # Erst rechnen, wenn von jedem der vier Topics mindestens eine Nachricht da ist.
        # Jede Variable einzeln mit "is None" prüfen: Nur so erkennt die Typprüfung
        # (Pylance), dass sie danach nicht mehr None sind.
        if (self._rgb is None or self._depth is None
                or self._camera_info is None or self._extrinsics is None):
            return

        img = self._bridge.imgmsg_to_cv2(self._rgb, desired_encoding="bgr8")
        # Tiefenbild: 32-Bit-Float, ein Kanal, Abstand entlang der optischen Achse in Metern
        depth = self._bridge.imgmsg_to_cv2(self._depth, desired_encoding="32FC1")
        cv2.imwrite("/tmp/rgb.png", img)

        # Intrinsik: k ist die 3x3-Kameramatrix zeilenweise als 9er-Liste
        # [fx, 0, cx,  0, fy, cy,  0, 0, 1]
        k = self._camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]

        # Extrinsik: Lage (Rotation) und Position (Translation) der Kamera im Frame world
        q = self._extrinsics.transform.rotation
        rotation = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        t = self._extrinsics.transform.translation
        translation = [t.x, t.y, t.z]

        # Kopie für die Markierungen: img selbst bleibt unverändert, weil die Masken daraus
        # berechnet werden 
        debug_img = img.copy()

        for color in ("red", "blue"):
            mask = color_mask(img, color)
            cv2.imwrite(f"/tmp/mask_{color}.png", mask)

            objects = find_objects(mask)
            centres = [(round(u), round(v)) for u, v, _ in objects]

            positions = []
            for u, v in centres:
                d = float(depth[v, u])  # numpy-Bild: erst Zeile v, dann Spalte u
                if not math.isfinite(d) or d <= 0.0:
                    continue  # kein gültiger Tiefenwert an diesem Pixel
                p_camera = pixel_to_camera(u, v, d, fx, fy, cx, cy)
                p_world = camera_to_world(p_camera, rotation, translation)
                positions.append(tuple(round(float(c), 3) for c in p_world))

            self.get_logger().info(f"{color}: {len(positions)} object(s) at {positions}")

            # Mittelpunkt jedes Objekts im Bild markieren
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
