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
    Rückgabe: Liste [(u, v, area, corners), ...], größtes Objekt zuerst, mit
              u, v: Schwerpunkt in Pixeln (u = Spalte, v = Zeile, Ursprung oben links)
              area: Fläche in Pixeln
              corners: numpy-Array (4, 2) mit den Ecken [u, v] des kleinsten gedrehten
                       Rechtecks um das Objekt; benachbarte Ecken folgen aufeinander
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

        # Kleinstes gedrehtes Rechteck um die Kontur, ((Mitte), (Breite, Höhe), Winkel),
        # und daraus seine 4 Ecken. Aus einer Kante berechnet die Node später, wie weit
        # das Objekt um die z-Achse gedreht liegt.
        corners = cv2.boxPoints(cv2.minAreaRect(contour))

        objects.append((u, v, area, corners))

    # Größtes Objekt zuerst
    objects.sort(key=lambda obj: obj[2], reverse=True)
    return objects
