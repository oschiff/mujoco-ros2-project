"""
Findet einzelne Objekte in einer Farbmaske.

Jeder zusammenhängende weiße Fleck der Maske ist ein Objekt.
"""
import cv2

# Mindestfläche eines Objekts in Pixeln. Gemessen im Kamerabild der Simulation:
# kleinstes echtes Objekt in der Simulation hat eine Fläche von ca. 200 px, Krümel 0 px.
# 100 liegt sicher dazwischen und lässt Luft für teilweise verdeckte Objekte.
MIN_AREA = 100


def find_objects(mask, min_area=MIN_AREA):
    """
    Findet die Objekte (zusammenhängende weiße Flecken) in einer Maske.

    mask: Maske (Höhe, Breite), 255 = Pixel hat die Farbe, 0 = nicht.
    min_area: Mindestfläche in Pixeln; kleinere Flecken (Krümel) werden ignoriert.
    Rückgabe: Liste [(u, v, area), ...] mit dem Schwerpunkt (u = Spalte, v = Zeile, Ursprung
              oben links) und der Fläche jedes Objekts in Pixeln, größtes Objekt zuerst.
    """
    # Nur die äußeren Umrisse. Löcher innerhalb eines Flecks werden ignoriert
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    objects = []
    for contour in contours:
        area = cv2.contourArea(contour)
        # Zu kleine Flecken überspringen; schützt auch vor Division durch 0 (m00 = Fläche)
        if area < min_area:
            continue

        # Schwerpunkt über die Momente der Kontur: u = m10 / m00, v = m01 / m00
        m = cv2.moments(contour)
        # u = Gewichtete Pixelkoordinate in Spaltenrichtung x (von oben links nach rechts)
        u = m["m10"] / m["m00"]
        # v = Gewichtete Pixelkoordinate in Zeilenrichtung y (von oben links nach unten)
        v = m["m01"] / m["m00"]

        objects.append((u, v, area))

    # Größtes Objekt zuerst
    objects.sort(key=lambda obj: obj[2], reverse=True)
    return objects
