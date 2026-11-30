"""
Detection-Node: erkennt rote und blaue Objekte und meldet ihre Lage im Frame world.

Abonniert RGB-Bild, Tiefenbild, Intrinsik und Extrinsik der Simulationskamera und merkt sich
jeweils nur die neueste Nachricht. Gerechnet wird erst auf Anfrage über die Services
/detect_red_object und /detect_blue_object (Typ object_detection_msgs/srv/DetectObjects):
Farbmaske, Objekte, Pixel -> world, Suchbereichsfilter. Die Antwort enthält pro Objekt die
Objektmitte (z = halbe Höhe) und den Drehwinkel um die z-Achse.

Die eigentliche Logik liegt ROS-frei in color_filter, object_finder und geometry.
Die Empfangsraten der Topics werden zur Diagnose auf Debug-Level geloggt.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Pose, TransformStamped

from cv_bridge import CvBridge

from object_detection.color_filter import color_mask
from object_detection.object_finder import find_objects
from object_detection.geometry import (
    camera_to_world,
    edge_angle,
    is_within_search_area,
    pixel_to_camera,
    quaternion_to_matrix,
    z_rotation_to_quaternion,
)

from object_detection_msgs.srv import DetectObjects  # type: ignore


# Abstand der Debug-Ausgabe der Empfangsraten in Sekunden
RATE_LOG_PERIOD = 2.0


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

        self.create_service(
            srv_type=DetectObjects,
            srv_name="/detect_red_object",
            callback=lambda req, res: self._on_detection_request("red", req, res),
        )
        self.create_service(
            srv_type=DetectObjects,
            srv_name="/detect_blue_object",
            callback=lambda req, res: self._on_detection_request("blue", req, res),
        )

        self.create_timer(RATE_LOG_PERIOD, self._log_rates)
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

    def _on_detection_request(self, color, _request, response):
        """
        Service-Callback: erkennt die Objekte einer Farbe und füllt die Response.

        color: "red" oder "blue", per lambda beim Anlegen des Service festgelegt
        _request: leere Anfrage (DetectObjects.Request), wird nicht gebraucht
        response: von rclpy angelegte, leere Antwort (DetectObjects.Response)
        Rückgabe: die gefüllte Response; rclpy schickt sie an den Client zurück
        """
        # Ohne Kameradaten keine Erkennung: success = False unterscheidet diesen Fall
        # von "Daten da, aber keine Objekte gefunden" (success = True, leere Liste)
        if (self._rgb is None or self._depth is None
                or self._camera_info is None or self._extrinsics is None):
            self.get_logger().warning(f"Detection request ({color}): no camera data yet")
            response.success = False
            return response

        detections = self._detect(color)

        for (x, y, z), angle in detections:
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            qx, qy, qz, qw = z_rotation_to_quaternion(angle)
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            response.objects.poses.append(pose)

        response.objects.header.frame_id = "world"
        response.objects.header.stamp = self._rgb.header.stamp
        response.success = True

        angles_deg = [round(math.degrees(angle)) for _, angle in detections]
        self.get_logger().info(
            f"Detection request ({color}): {len(detections)} object(s) found, "
            f"rotation about z [deg]: {angles_deg}")
        return response

    def _detect(self, color):
        """
        Erkennt die Objekte einer Farbe im aktuellen Bild und gibt ihre Lage in world zurück.

        color: "red" oder "blue"
        Rückgabe: Liste [([x, y, z], winkel), ...] nur für Objekte im Suchbereich, mit
                  [x, y, z]: Objektmitte in Metern im Frame world (z = halbe Objekthöhe)
                  winkel: Drehwinkel des Objekts um die z-Achse in Radiant, [-pi/2, pi/2)
        """
        if (self._rgb is None or self._depth is None
                or self._camera_info is None or self._extrinsics is None):
            return []

        img = self._bridge.imgmsg_to_cv2(self._rgb, desired_encoding="bgr8")
        depth = self._bridge.imgmsg_to_cv2(self._depth, desired_encoding="32FC1")

        mask = color_mask(img, color)
        objects = find_objects(mask)

        # Intrinsik: k ist die 3x3-Kameramatrix zeilenweise als 9er-Liste
        # [fx, 0, cx,  0, fy, cy,  0, 0, 1]
        k = self._camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]

        # Extrinsik: Lage (Rotation) und Position (Translation) der Kamera im Frame world
        q = self._extrinsics.transform.rotation
        rotation = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        t = self._extrinsics.transform.translation
        translation = [t.x, t.y, t.z]

        def to_world(u, v, d):
            """Pixel (u, v) mit Tiefe d -> Punkt [x, y, z] im Frame world."""
            return camera_to_world(pixel_to_camera(u, v, d, fx, fy, cx, cy), rotation, translation)

        detections = []
        for u, v, _, corners in objects:
            # Ganze Pixel, weil damit im Tiefenbild indiziert wird
            u, v = round(u), round(v)
            d = float(depth[v, u])  # numpy-Bild: erst Zeile v, dann Spalte u
            if not math.isfinite(d) or d <= 0.0:
                continue  # kein gültiger Tiefenwert an diesem Pixel

            p_world = to_world(u, v, d)
            if not is_within_search_area(p_world):
                continue

            # Drehwinkel aus der Kante zwischen zwei benachbarten Ecken des Rechtecks.
            # Beide Ecken bekommen die Tiefe des Schwerpunkts: Ihr eigener Tiefenwert liegt
            # am Rand der Oberseite und kann schon den Boden treffen.
            (u0, v0), (u1, v1) = corners[0], corners[1]
            angle = edge_angle(to_world(u0, v0, d), to_world(u1, v1, d))

            # Greifer soll auf halber Objekthöhe greifen, nicht auf der Oberseite.
            # Die Objekte stehen auf dem Tisch (z = 0), also Mitte = Oberkante / 2.
            p_world[2] = p_world[2] / 2
            # Liste mit Python-floats statt numpy-Array, wie es die Point-Nachricht erwartet
            detections.append((p_world.tolist(), angle))

        return detections

    def _log_rates(self):
        """Loggt die Empfangsraten der Kamera-Topics (Debug-Level) und setzt die Zähler zurück."""
        rates = ", ".join(
            f"{name} {count / RATE_LOG_PERIOD:.0f} Hz" for name, count in self._counts.items())
        self.get_logger().debug(rates)
        for name in self._counts:
            self._counts[name] = 0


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
