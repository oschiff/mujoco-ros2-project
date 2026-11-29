"""Umrechnungen zwischen Pixel-, Kamera- und Weltkoordinaten (ohne ROS, mit pytest testbar)."""
import numpy as np


# Suchbereich im Frame world in Metern: der Objektbereich zwischen den Kisten. Objekte, die
# schon in einer Kiste liegen (x = +-0,40), werden so nicht erneut erkannt.
SEARCH_X_MIN = -0.25  # Innenwand linke Kiste: -0,40 + 0,30 / 2
SEARCH_X_MAX = 0.25   # Innenwand rechte Kiste: 0,40 - 0,30 / 2
SEARCH_Y_MIN = 0.20   # Puffer vor der Roboterbasis (Objekte ab y = 0,33)
SEARCH_Y_MAX = 0.80   # Hintere Tischkante: 0,3 + 1,0 / 2


def pixel_to_camera(u, v, depth, fx, fy, cx, cy):
    """
    Rechnet Pixelkoordinaten (u, v) und Tiefenwert in Kamerakoordinaten (x, y, z) um.

    u: Spalte im Bild (von links nach rechts)
    v: Zeile im Bild (von oben nach unten)
    depth: Tiefenwert in Metern (Abstand entlang der optischen Achse)
    fx, fy: Brennweiten in Pixeln
    cx, cy: optisches Zentrum (Bildhauptpunkt) in Pixeln
    Rückgabe: numpy-Array [x, y, z] in Metern im Kamera-Frame (ROS-Optik-Konvention:
              x nach rechts, y nach unten, z nach vorne in Blickrichtung)
    """
    x = ((u - cx) / fx) * depth
    y = ((v - cy) / fy) * depth
    z = depth
    return np.array([x, y, z])


def quaternion_to_matrix(qx, qy, qz, qw):
    """
    Rechnet ein Quaternion (qx, qy, qz, qw) in eine 3x3-Rotationsmatrix um.

    qx, qy, qz: Vektorteil, qw: Skalarteil (Reihenfolge wie in ROS)
    Rückgabe: 3x3-Rotationsmatrix als numpy-Array; ihre Spalten sind die gedrehten
              x-, y- und z-Achsen
    """
    # Normieren: die Formel gilt nur für Einheits-Quaternionen (Länge 1)
    norm = np.sqrt(qx**2 + qy**2 + qz**2 + qw**2)
    qx /= norm
    qy /= norm
    qz /= norm
    qw /= norm

    # Auf der Diagonale jeweils 1 - 2 * (Summe der Quadrate der beiden anderen Achsen)
    return np.array([
        [1 - 2 * (qy**2 + qz**2), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx**2 + qz**2), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx**2 + qy**2)],
    ])


def camera_to_world(p_camera, rotation, translation):
    """
    Rechnet einen Punkt vom Kamera-Frame in den Frame world um: p_world = R * p_camera + t.

    p_camera: Punkt [x, y, z] in Metern im Kamera-Frame
    rotation: 3x3-Rotationsmatrix der Kamera in world (aus quaternion_to_matrix)
    translation: Position [x, y, z] der Kamera in world in Metern
    Rückgabe: numpy-Array [x, y, z] in Metern im Frame world
    """
    return rotation @ np.asarray(p_camera) + np.asarray(translation)


def is_within_search_area(p_world):
    """
    Prüft, ob ein Punkt im Frame world innerhalb des vordefinierten Suchbereichs liegt.

    p_world: Punkt [x, y, z] in Metern im Frame world
    Rückgabe: True, wenn der Punkt innerhalb des Suchbereichs liegt, sonst False
    """
    x, y, _ = p_world
    if SEARCH_X_MIN is not None and x <= SEARCH_X_MIN:
        return False
    if SEARCH_X_MAX is not None and x >= SEARCH_X_MAX:
        return False
    if SEARCH_Y_MIN is not None and y <= SEARCH_Y_MIN:
        return False
    if SEARCH_Y_MAX is not None and y >= SEARCH_Y_MAX:
        return False
    return True
