# Task Planning

Die Ablaufplanung fragt die Objekterkennung ab und sortiert rote Objekte in die linke
und blaue Objekte in die rechte Kiste. Sie läuft als eigener Compose-Dienst
`task_planning` in einem ROS-2-Humble-Container.

## Dieser Ordner

| Pfad | Aufgabe |
|---|---|
| `Dockerfile` | Baut beide Schnittstellenpakete mit `colcon` und startet das Sortierskript. |
| `sort_objects.py` | Wählt das nächste Objekt aus und führt den Greif- und Ablageablauf aus. |
| `ros2_ws/src/mujoco_sim_msgs/` | Schnittstellen für Bewegung und Greifer. |
| `ros2_ws/src/object_detection_msgs/` | Schnittstelle für die Abfrage erkannter Objekte. |

## ROS-2-Schnittstellen

| Name | Typ | Verwendung |
|---|---|---|
| `/detect_red_object`, `/detect_blue_object` | Service `object_detection_msgs/srv/DetectObjects` | Fragt Objektposen der gewählten Farbe im Frame `world` ab. |
| `/mj/move_to_pose` | Action `mujoco_sim_msgs/action/MoveToPose` | Fährt mit dem TCP eine Zielpose an und prüft das Bewegungsergebnis. |
| `/mj/move_gripper` | Service `mujoco_sim_msgs/srv/MoveGripper` | Öffnet oder schließt den Greifer und prüft beim Schließen `object_grasped`. |

Details zur Antwort der Erkennung stehen in der [README der Objekterkennung](../docker-object-detection/README.md).

## Ablauf

1. Auf ROS-2-Schnittstellen und verwertbare Kameradaten warten.
2. Zuerst Rot abfragen. Sobald kein rotes Objekt erkannt wird, Blau abfragen.
   Den ersten Treffer der jeweiligen Antwort wählen.
3. Den Greifer öffnen, bei `z = 0.200 m` über das Objekt fahren, auf die gemeldete
   Greifhöhe absenken und schließen. Bei bestätigtem Griff senkrecht anheben,
   zur passenden Kiste fahren und dort öffnen.
4. Nach der Ablage eine Erkennung mit neuerem Bildzeitstempel verwenden.
   Sobald beide Farben im Suchbereich fehlen, endet der Ablauf. Fehlgeschlagene
   Bewegungen, fehlgeschlagene Griffe und Zeitüberschreitungen führen zum Abbruch.

## Starten und testen

Die Befehle für den gemeinsamen Start mit GPU oder CPU-Rendering stehen in der
[Projekt-README](../README.md#docker-composeyml). Bei einem vollständigen Test
müssen die Objekte in den zugehörigen Kisten liegen und `task_planning` mit
Exit-Code `0` enden.

## Grenzen

Die Ablagekoordinaten, die Transporthöhe und die Greiferorientierung sind auf die
vorhandene MuJoCo-Arbeitszelle abgestimmt. Das Skript verwendet die erkannte
Position inklusive Greifhöhe und eine feste Greiferorientierung. Der von der
Erkennung gelieferte Drehwinkel geht derzeit nicht in die Greiferpose ein.
Gedrehte Quader können deshalb beim Greifen scheitern.