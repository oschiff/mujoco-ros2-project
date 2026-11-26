"""
Farbfilter für die Objekterkennung.

Erzeugt aus einem Kamerabild eine Maske, in der die Pixel einer Farbe (rot oder blau) weiß
(255) und alle anderen schwarz (0) sind. Bewusst ohne ROS, damit es mit pytest testbar ist.
"""
import cv2
import numpy as np

# HSV-Grenzen [H, S, V] in OpenCV-Skalierung: H 0-179 (halbe Grad), S und V 0-255.
#
# Gemessen im Kamerabild der Simulation (rgb.png):
#   blaue Objekte   H 114-116, S 188-225, V 247-255
#   rote Objekte    H 0,       S 184-226, V 225-255
#   Boden (Fliesen) H 105,     S 128-172, V 107-143   <- auch "blau", muss raus
#   Tisch (beige)   H 21-26,   S 73-90,   V 255
#   Seitenwände     gleicher Farbton wie die Oberseite, aber V ~60
#
# Die Kamera schaut schräg und sieht bei hohen Objekten auch die dunklere Seitenwand. Die
# soll nicht zur Maske gehören, sonst rutscht der Schwerpunkt von der Oberseite weg. Darum
# V >= 150 bei beiden Farben; höher nicht, sonst fallen die schattierten Kugeln heraus.

# Blau: H 108-125 schließt den Boden aus (H 105). S >= 150 und V >= 150 trennen zusätzlich
# die kräftigen, hellen Objekte vom gräulichen, dunkleren Boden.
BLUE_LOWER = np.array([108, 150, 150])
BLUE_UPPER = np.array([125, 255, 255])

# Rot liegt am Anfang UND am Ende der H-Skala (0° = 360° auf dem Farbkreis), daher zwei
# Bereiche. S >= 150 schließt den beigen Tisch aus (S <= 90), V >= 150 die Seitenwände.
RED_LOWER_1 = np.array([0, 150, 150])     # Rot, Anfang der H-Skala
RED_UPPER_1 = np.array([10, 255, 255])
RED_LOWER_2 = np.array([170, 150, 150])   # Rot, Ende der H-Skala
RED_UPPER_2 = np.array([179, 255, 255])


def color_mask(bgr_image, color) -> np.ndarray:
    """
    Erzeugt eine Maske für die angegebene Farbe.

    bgr_image: Kamerabild als numpy-Array (Höhe, Breite, 3) in BGR-Reihenfolge (OpenCV).
    color: "red" oder "blue".
    Rückgabe: Maske (Höhe, Breite), 255 = Pixel hat die Farbe, 0 = nicht.
    """
    hsv_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)

    if color == "blue":
        return cv2.inRange(hsv_image, BLUE_LOWER, BLUE_UPPER)
    if color == "red":
        mask_1 = cv2.inRange(hsv_image, RED_LOWER_1, RED_UPPER_1)
        mask_2 = cv2.inRange(hsv_image, RED_LOWER_2, RED_UPPER_2)
        # Ein Pixel ist rot, wenn es in Bereich 1 ODER in Bereich 2 liegt
        return cv2.bitwise_or(mask_1, mask_2)
    raise ValueError(f"Farbe muss 'red' oder 'blue' sein, nicht {color!r}")
