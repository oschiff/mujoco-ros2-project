# Ablaufplanung

Sortiert die roten Objekte in die linke Kiste und die blauen in die rechte. Die Node
`/planning_node` fragt die [Objekterkennung](../docker-object-detection/README.md) nach der
Lage der Objekte und steuert Arm und Greifer über die [Simulation](../docker-mujoco-sim/README.md).
Sie läuft im eigenen Container `mujoco-planning`. Der Dienst in Docker Compose heißt
`task_planning`.

## Dieser Ordner

```text
Dockerfile                    Image auf Basis von ROS 2 Humble, baut den Workspace
ros2_ws/src/
  task_planning/              Python-Paket mit der Node planning_node
    task_planning/
      planning_node.py        ROS-Clients, Wartezeiten und Rückmeldungen
      planner.py              Objektauswahl, Greifpose, Ablage und Rückfahrt
    test/                     pytest-Tests und ROS-2-Linter
    resource/task_planning    Eintrag im Paketindex
    package.xml               Abhängigkeiten des Pakets
    setup.py                  Installation und Einstiegspunkt planning_node
    setup.cfg                 Installationspfad für ros2 run
  mujoco_sim_msgs/            Interface-Paket für Arm und Greifer
  object_detection_msgs/      Interface-Paket für die Objekterkennung
```

Die Sortierlogik in `planner.py` kommt ohne ROS aus. Im Test übernimmt `FakeRobot` die
Aufrufe für Erkennung, Bewegung und Greifer. Im Container stellt die Klasse `Robot`
in `planning_node.py` dafür die ROS-Verbindungen her.

## Schnittstellen

**Ruft auf**

| Name | Typ | Verwendung |
|---|---|---|
| `/detect_red_object` | `object_detection_msgs/srv/DetectObjects` | Rote Objekte abfragen |
| `/detect_blue_object` | `object_detection_msgs/srv/DetectObjects` | Blaue Objekte abfragen |
| `/mj/move_gripper` | `mujoco_sim_msgs/srv/MoveGripper` | Greifer öffnen und schließen |
| `/mj/move_to_pose` | `mujoco_sim_msgs/action/MoveToPose` | Werkzeugmittelpunkt (TCP) zur Zielpose fahren |

### Die Antwort der Objekterkennung

Beide Services haben einen leeren Request. Der Name legt die Farbe fest. Die Planung
prüft `success`, den Frame `world` und die Aufnahmezeit. Als Referenz dient das erste
gültige Bild nach der Rückkehr in die Home-Pose. Die Auswahl erfolgt mit einem neueren Bild.

| `success` | `objects.poses` | Was die Planung macht |
|---|---|---|
| `false` | leer | Auf Kameradaten warten und erneut anfragen |
| `true` | leer | Nach Rot noch Blau prüfen. Sind beide Listen leer, endet der Durchlauf. |
| `true` | gefüllt | Ersten Eintrag wählen, also das größte Objekt im Bild der angefragten Farbe |

**Beispiel** für den ersten roten Quader der Startszene, in Metern gerundet

| Schritt | x | y | z |
|---|---:|---:|---:|
| Home | −0,134 | 0,250 | 0,400 |
| Über dem Quader | 0,101 | 0,641 | 0,200 |
| Greifpunkt | 0,101 | 0,641 | 0,020 |
| Erste Ablage links | −0,445 | 0,515 | 0,200 |

Die Erkennung liefert die Objektmitte. Die Planung übernimmt `position.z` direkt als
Greifhöhe. Für einen Drehwinkel `a` um die Hochachse liefert die Erkennung das Quaternion
`(0, 0, sin(a/2), cos(a/2))`. Der nach unten gerichtete Greifer erhält
`(cos(a/2), sin(a/2), 0, 0)`. Die Reihenfolge ist jeweils `(x, y, z, w)`.

### Bewegung und Greifer

Die Action erhält die Zielpose in `target_pose` mit `header.frame_id = "world"`.
Nach der Zielannahme wartet die Planung auf das Ergebnis und prüft sowohl den
Action-Status als auch `result.success`.

| Rückmeldung beim Schließen | Bedeutung | Nächster Schritt |
|---|---|---|
| `success=True, object_grasped=True` | Objekt gegriffen | Anheben und zur Kiste fahren |
| `success=True, object_grasped=False` | Befehl ausgeführt, Griff leer | Öffnen, anheben, nach Home fahren und neu erkennen |
| `success=False` | Greiferbefehl fehlgeschlagen | Bei fehlendem Anfangszustand erneut versuchen, sonst abbrechen |

## Funktionsweise

1. **Start.** Auf die Services und den Action-Server warten. Den Greifer auf 0,085 m öffnen
   und nach Home fahren, damit der Arm den Suchbereich freigibt.
2. **Auswahl.** In jeder Runde zuerst Rot abfragen. Ist die Liste leer, Blau abfragen.
   Position und Orientierung prüfen und den nächsten freien Ablagepunkt bestimmen.
3. **Greifen.** Auf 0,200 m Höhe über das Objekt fahren, senkrecht absenken und mit
   `width = 0.0` schließen. Nach drei Fehlgriffen in Folge endet der Lauf mit einem Fehler.
4. **Ablegen.** Senkrecht anheben und den Greifer über der passenden Kiste öffnen.
   Die Kistenmitten liegen bei (−0,400, 0,450) und (0,400, 0,450) m. Vier Ablagepunkte
   pro Kiste liegen jeweils um ±45 mm in x und ±65 mm in y versetzt.
5. **Rückfahrt.** Wieder den Punkt über der Greifstelle anfahren, dann Home. Dieser
   Zwischenpunkt vermeidet den in der Startszene beobachteten Abbruch auf der direkten
   Rückfahrt. Danach die Objekte neu erkennen.

## Starten und testen

Alle Befehle im Projektordner ausführen. Für den vollständigen Durchlauf mit frischer Szene:

```bash
docker compose up --build
```

Ohne GPU-Zugriff in Docker:

```bash
docker compose -f docker-compose.yml -f docker-compose.nogpu.yml up --build
```

In einem zweiten Terminal die Ausgabe und den Exit-Code prüfen:

```bash
docker compose logs task_planning
docker compose ps -a task_planning
```

In der Startszene sollten am Ende vier rote Objekte links und vier blaue rechts liegen.
Die Planung endet mit Exit-Code 0. Die letzten Meldungen lauten dann:

```text
Keine roten oder blauen Objekte im Suchbereich.
Abgelegt: {'red': 4, 'blue': 4}
```

### Unit-Tests und Linter

Die 19 Funktionstests laufen lokal mit Python und pytest, auch ohne ROS:

```bash
(cd docker-task-planning/ros2_ws/src/task_planning && python3 -m pytest test/test_planner.py -v)
```

Für die ROS-2-Prüfungen das Image einmal bauen. Der folgende Aufruf bindet das lokale Paket
ein. Die Simulation und die Objekterkennung können dabei ausgeschaltet bleiben.

```bash
docker compose build task_planning
docker compose run --rm --no-deps \
  -v "$PWD/docker-task-planning/ros2_ws/src/task_planning:/pkg:ro" \
  -w /pkg task_planning python3 -m pytest -p no:cacheprovider test/ -v
```

| Datei | Prüft |
|---|---|
| `test_planner.py` | Greifpose, Reihenfolge, Ablageplätze, Rückfahrt, Fehlgriffe und Abbruch |
| `test_flake8.py` | Python-Code mit ament_flake8 |
| `test_pep257.py` | Docstrings mit ament_pep257 |
| `test_copyright.py` | Copyright-Vermerke. Wie in der Paketvorlage mit `skip` deaktiviert. |

## Grenzen

- Vier Ablageplätze pro Farbe sind für die Startszene vorgesehen. Bei einem Neustart
  der Planung beginnen die Zähler wieder bei null.
- Der Zähler erfasst die Freigabe über der Kiste. Die tatsächliche Endlage wird im
  MuJoCo-Fenster geprüft.
- Die Wegpunkte sind auf die Arbeitszelle abgestimmt. Ob sich eine Strecke mit den
  Gelenkgrenzen des Arms fahren lässt, prüft der Bewegungsserver.
