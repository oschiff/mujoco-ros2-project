"""Sortierablauf ohne ROS-Abhängigkeiten. Alle Positionen in Metern."""
from dataclasses import dataclass
import math

HOME = (-0.134, 0.250, 0.400)
TRANSPORT_Z = 0.200
BOXES = {'red': (-0.400, 0.450), 'blue': (0.400, 0.450)}
OFFSETS = ((-0.045, 0.065), (0.045, 0.065), (-0.045, -0.065), (0.045, -0.065))
MAX_ATTEMPTS = 3


@dataclass(frozen=True)
class Target:
    """Store the validated grasp position and gripper orientation."""

    x: float
    y: float
    z: float
    rotation: tuple


def target_from_pose(pose):
    """Validate a world pose and orient the gripper downwards."""
    p, q = pose.position, pose.orientation
    if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))):
        raise ValueError('Ungültige Objektpose')
    if not 0 < p.z < TRANSPORT_Z or abs(p.x) >= 0.25 or not 0.20 < p.y < 0.80:
        raise ValueError('Greifposition außerhalb des Suchbereichs')
    if abs(q.x) > 1e-6 or abs(q.y) > 1e-6 or not math.isclose(
            math.hypot(q.z, q.w), 1.0, abs_tol=1e-5):
        raise ValueError('Ungültige Drehung um die Hochachse')
    half = math.atan2(q.z, q.w)
    return Target(p.x, p.y, p.z, (math.cos(half), math.sin(half), 0.0, 0.0))


def drop_point(color, index):
    """Return the next release point for one bin."""
    if not 0 <= index < len(OFFSETS):
        raise RuntimeError(f'Keine freie Ablageposition für {color}')
    x, y = BOXES[color]
    dx, dy = OFFSETS[index]
    return x + dx, y + dy, TRANSPORT_Z


def choose(detect):
    """Select the first detected object, giving red priority."""
    for color in ('red', 'blue'):
        poses = detect(color)
        if poses:
            return color, target_from_pose(poses[0])
    return None


def open_gripper(robot):
    """Open the fingers and check that the object was released."""
    if robot.grip(0.085):
        raise RuntimeError('Greifer meldet weiterhin ein Objekt')


def pick(robot, target):
    """Grasp the target and lift back to transport height."""
    above = (target.x, target.y, TRANSPORT_Z, target.rotation)
    robot.move(*above)
    robot.move(target.x, target.y, target.z, target.rotation)
    grasped = robot.grip(0.0)
    if not grasped:
        open_gripper(robot)
    robot.move(*above)
    return grasped


def run(robot, once=False):
    """Sort until the table is clear or the requested single pick succeeds."""
    counts = dict.fromkeys(BOXES, 0)
    misses = 0
    open_gripper(robot)
    robot.move(*HOME)
    while True:
        selection = choose(robot.detect)
        if selection is None:
            print('Keine roten oder blauen Objekte im Suchbereich.')
            return counts
        color, target = selection
        destination = drop_point(color, counts[color])
        print(f'{color}: {target}')
        if not pick(robot, target):
            robot.move(*HOME)
            misses += 1
            print(f'Fehlgriff {misses}/{MAX_ATTEMPTS}')
            if misses >= MAX_ATTEMPTS:
                raise RuntimeError('Drei Fehlgriffe in Folge')
            continue

        robot.move(*destination, target.rotation)
        open_gripper(robot)
        counts[color] += 1
        misses = 0
        print(f'{color}: abgelegt ({counts[color]})')
        # Die beiden Abschnitte des Hinwegs rückwärts fahren.
        robot.move(target.x, target.y, TRANSPORT_Z, target.rotation)
        robot.move(*HOME)
        if once:
            return counts
