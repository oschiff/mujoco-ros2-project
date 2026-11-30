# Objekterkennung

Erkennt die roten und blauen Objekte im Kamerabild der Arbeitszelle und liefert ihre Lage im
Frame `world`: Position der Objektmitte und Drehwinkel um die z-Achse. Die Komponente läuft in
einem eigenen Container und bietet ihr Ergebnis über zwei ROS-2-Services an, die die
Ablaufplanung aufruft.

## Dieser Ordner

```
Dockerfile                    Image auf Basis von ROS 2 Humble, baut den Workspace
ros2_ws/src/
  object_detection/           Python-Paket mit der Node detection_node
    object_detection/
      detection_node.py       ROS-Node: Topics abonnieren, Services anbieten
      color_filter.py         Farbmaske rot/blau im HSV-Farbraum
      object_finder.py        Objekte in der Maske finden: Schwerpunkt, Fläche, Ecken
      geometry.py             Pixel -> Kamera -> world, Suchbereich, Drehwinkel
    test/                     pytest-Tests (ohne ROS lauffähig) und Linter
  object_detection_msgs/      Interface-Paket mit dem Service-Typ DetectObjects
```

Die Logik in `color_filter.py`, `object_finder.py` und `geometry.py` kommt ohne ROS aus und ist
mit pytest getestet. `detection_node.py` verbindet sie nur mit ROS.

## Schnittstellen

**Abonniert** (von der Simulation):

| Topic | Typ | Verwendung |
|---|---|---|
| `/mj/camera/rgb` | `sensor_msgs/Image` | Farbsegmentierung |
| `/mj/camera/depth` | `sensor_msgs/Image` | Tiefe am Objektschwerpunkt |
| `/mj/camera/camera_info` | `sensor_msgs/CameraInfo` | Intrinsik: fx, fy, cx, cy |
| `/mj/camera/extrinsics` | `geometry_msgs/TransformStamped` | Kamerapose in `world` |

Die Node speichert jeweils nur die neueste Nachricht. Gerechnet wird erst bei einer Anfrage.

**Bietet an:**

| Service | Typ |
|---|---|
| `/detect_red_object` | `object_detection_msgs/srv/DetectObjects` |
| `/detect_blue_object` | `object_detection_msgs/srv/DetectObjects` |

Beide Services haben denselben Typ. Die Farbe ergibt sich aus dem Namen, der **Request ist
leer**: Beim Aufruf wird nichts mitgeschickt.

### Die Response

> **Kurz:** Die Response enthält für jedes Objekt der angefragten Farbe, das noch zwischen den
> Kisten liegt, eine Pose im Frame `world`. Die **Position ist direkt der Greifpunkt**
> (Objektmitte, z = halbe Höhe), die **Orientierung ist die Drehung des Objekts** auf dem Tisch.
> Vor der Auswertung immer `success` prüfen.

**Aufbau:**

```
DetectObjects.Response
├── success : bool
└── objects : geometry_msgs/PoseArray
    ├── header
    │   ├── stamp    : Aufnahmezeit des ausgewerteten Kamerabildes
    │   └── frame_id : immer "world"
    └── poses[] : geometry_msgs/Pose        ← ein Eintrag pro Objekt, größtes (im Bild) zuerst
        ├── position    : geometry_msgs/Point
        │   ├── x, y : Objektmitte in m
        │   └── z    : halbe Objekthöhe in m (= Greifhöhe, Objekte stehen auf dem Tisch z = 0)
        └── orientation : geometry_msgs/Quaternion
            ├── x, y : immer 0
            └── z, w : sin(a/2), cos(a/2) mit a = Drehwinkel des Objekts um die z-Achse
```

**Felder im Detail:**

| Feld | Einheit | Bedeutung |
|---|---|---|
| `success` | – | `false`: noch keine Kameradaten, es wurde **nicht** erkannt. `true`: Erkennung lief |
| `objects.header.frame_id` | – | immer `"world"`: Ursprung Roboterbasis auf der Tischoberfläche, z nach oben |
| `objects.poses[i].position.x/y` | m | Mitte des Objekts von oben gesehen |
| `objects.poses[i].position.z` | m | halbe Objekthöhe: Hier soll der TCP beim Greifen hin |
| `objects.poses[i].orientation` | Quaternion | reine Drehung um z. Winkel zurückrechnen: `a = 2 * atan2(z, w)` |

**Drehwinkel a:**

- Er liegt im Bereich **[-90°, 90°)** und ist der Winkel einer Objektkante gegenüber der x-Achse
  von `world`, positiv gegen den Uhrzeigersinn (von oben gesehen).
- Für Quader zählt er: Der Greifer muss um denselben Winkel um die Hochachse gedreht werden,
  damit die Finger parallel zu zwei Kanten schließen. Der 7×7-Quader passt über die Diagonale
  (9,9 cm) nicht in den Greifer (8,5 cm).
- Für **Kugeln und Zylinder ist er bedeutungslos** (zufälliger Wert). Sie können in jeder
  Ausrichtung gegriffen werden.

**Die drei möglichen Antworten:**

| Fall | `success` | `objects.poses` | Was die Planung tun sollte |
|---|---|---|---|
| noch keine Kameradaten | `false` | leer | kurz warten, erneut anfragen |
| keine Objekte der Farbe mehr im Suchbereich | `true` | leer | diese Farbe ist fertig sortiert |
| Objekte gefunden | `true` | ein Eintrag pro Objekt | ein Objekt greifen, danach **neu anfragen** |

Nach jedem Greifen neu anfragen: Die Response ist eine Momentaufnahme. Ein abgelegtes Objekt
liegt danach in einer Kiste und taucht in der nächsten Antwort nicht mehr auf.

**Beispiel** (rote Objekte in der Startszene, Werte gerundet):

| i | Objekt | position (x, y, z) in m | orientation (x, y, z, w) | Winkel a |
|---|---|---|---|---|
| 0 | Quader 7×7×4 | (0,101, 0,641, 0,020) | (0, 0, 0, 1) | 0° |
| 1 | Würfel 5×5×5 | (−0,119, 0,350, 0,025) | (0, 0, 0, 1) | 0° |
| 2 | Zylinder r 2,5 h 8 | (0,141, 0,518, 0,040) | (0, 0, 0, 1) | 0° |
| 3 | Kugel r 2,5 | (0,020, 0,336, 0,024) | (0, 0, 0,372, 0,928) | 44° (bedeutungslos) |

### Service im Terminal testen

Bei laufendem `docker compose up`, in einem zweiten Terminal aus dem Projektordner. Das geht
in jedem Container, der das Interface-Paket gebaut hat, also im Detection- oder später im
Planungs-Container:

```bash
docker compose exec object_detection bash
source /ros2_ws/install/setup.bash

# Typ und Kommentare anzeigen
ros2 interface show object_detection_msgs/srv/DetectObjects

# Prüfen, ob die Services angeboten werden
ros2 service list | grep detect

# Aufrufen (leerer Request, darum kein drittes Argument)
ros2 service call /detect_red_object object_detection_msgs/srv/DetectObjects
ros2 service call /detect_blue_object object_detection_msgs/srv/DetectObjects
```

Die Antwort erscheint als eine lange Zeile, gekürzt etwa so:

```
response:
object_detection_msgs.srv.DetectObjects_Response(success=True,
  objects=geometry_msgs.msg.PoseArray(header=std_msgs.msg.Header(stamp=..., frame_id='world'),
  poses=[geometry_msgs.msg.Pose(position=geometry_msgs.msg.Point(x=0.101, y=0.641, z=0.020),
                                orientation=geometry_msgs.msg.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)),
         ...]))
```

Im Log der Detection (`docker compose logs -f object_detection`) steht pro Aufruf eine Zeile,
zum Beispiel:

```
Detection request (red): 4 object(s) found, rotation about z [deg]: [0, 0, 0, 44]
```

## Nutzung aus der Ablaufplanung

1. Das Interface-Paket in den eigenen Workspace kopieren (Kopie, kein Symlink, wegen des
   Build-Kontexts):

   ```bash
   cp -r docker-object-detection/ros2_ws/src/object_detection_msgs docker-task-planning/ros2_ws/src/
   ```

2. In der `package.xml` des eigenen Pakets die Abhängigkeit eintragen:

   ```xml
   <depend>object_detection_msgs</depend>
   ```

3. Den Service aufrufen, zum Beispiel in Python:

   ```python
   import math
   from object_detection_msgs.srv import DetectObjects

   client = node.create_client(DetectObjects, "/detect_red_object")
   client.wait_for_service()
   future = client.call_async(DetectObjects.Request())
   # ... warten, bis future.done(), ohne den Executor zu blockieren ...
   response = future.result()

   if response.success:
       for pose in response.objects.poses:
           p, q = pose.position, pose.orientation
           angle = 2 * math.atan2(q.z, q.w)  # Drehwinkel des Objekts um z in Radiant
   ```

   Der Drehwinkel liegt im Bereich [-90°, 90°). Für Quader ist er der Winkel einer Kante
   gegenüber der x-Achse, für Kugeln und Zylinder hat er keine Bedeutung. Die Greiferpose
   (z. B. Greifer nach unten, um `angle` um die Hochachse gedreht) bestimmt die Planung.

## Funktionsweise

1. **Farbmaske:** Das RGB-Bild wird in HSV umgerechnet und mit festen Grenzen gefiltert. Rot liegt
   an beiden Enden der H-Skala und braucht daher zwei Bereiche. `V >= 150` schließt die
   dunkleren Seitenwände der Objekte aus, sodass nur die Oberseite übrig bleibt. Die gemessenen
   Werte stehen in `color_filter.py`.
2. **Objekte:** Jeder zusammenhängende Fleck der Maske mit mindestens 100 px ist ein Objekt.
   Daraus werden der Schwerpunkt (Momente) und das kleinste gedrehte Rechteck
   (`cv2.minAreaRect`) bestimmt.
3. **Pixel -> world:** Mit dem Tiefenwert d am Schwerpunkt gilt
   `p_cam = [(u - cx) / fx * d, (v - cy) / fy * d, d]` und dann `p_world = R * p_cam + t`,
   mit R und t aus `/mj/camera/extrinsics`.
4. **Suchbereich:** Nur Objekte mit -0,25 < x < 0,25 und 0,20 < y < 0,80 werden gemeldet, also
   der Bereich zwischen den Kisten. Bereits einsortierte Objekte werden so nicht erneut erkannt.
5. **Greifhöhe:** Die Kamera misst die Oberseite. Weil alle Objekte auf dem Tisch stehen
   (z = 0), liegt die Objektmitte bei der halben gemessenen Höhe.
6. **Drehwinkel:** Zwei benachbarte Ecken des Rechtecks werden ebenfalls nach `world`
   umgerechnet. Der Winkel ihrer Verbindungskante gegenüber der x-Achse ist der Drehwinkel.

Genauigkeit in der Simulation: Positionen liegen innerhalb von 1 cm der Sollwerte. Kugeln
liegen wegen des schrägen Blickwinkels etwa 6 mm in Richtung Kamera (+y) daneben.

## Starten und testen

Alles starten, aus dem Projektordner:

```bash
docker compose up --build
```

Service von Hand aufrufen: siehe [Service im Terminal testen](#service-im-terminal-testen).

Unit-Tests und Linter (flake8, pep257), aus `docker-object-detection/ros2_ws/src`. Das Paket
wird eingebunden, ein Rebuild ist dafür nicht nötig, die Simulation muss nicht laufen:

```bash
docker run --rm -v "$(pwd)/object_detection:/pkg" -w /pkg \
    mujoco-ros2-project-object_detection python3 -m pytest test/ -v
```

Die Empfangsraten der Kamera-Topics loggt die Node auf Debug-Level, standardmäßig sind sie
also nicht sichtbar. Zum Einschalten die Node mit `--ros-args --log-level detection_node:=debug`
starten.

## Grenzen

- Die Farbgrenzen sind auf die Beleuchtung und Farben der Simulation abgestimmt.
- Die Greifhöhe setzt voraus, dass Objekte auf dem Tisch stehen und nicht gestapelt sind.
- Berühren sich zwei Objekte derselben Farbe im Bild, werden sie als ein Objekt erkannt.
- Für den Drehwinkel wird für beide Ecken die Tiefe des Schwerpunkts verwendet. Der Fehler durch
  die schräge Kamera ist klein, der Greifer toleriert beim 7×7-Quader etwa ±14°.
