import math
from types import SimpleNamespace as Record

import pytest

from task_planning.planner import (
    BOXES, HOME, TRANSPORT_Z, choose, drop_point, run, target_from_pose,
)


def pose(angle=0, x=0.1, y=0.45, z=0.025):
    return Record(position=Record(x=x, y=y, z=z),
                  orientation=Record(x=0, y=0, z=math.sin(angle/2), w=math.cos(angle/2)))


@pytest.mark.parametrize("degrees", [0, 45, -45, 90, -90])
def test_rotation(degrees):
    half = math.radians(degrees) / 2
    target = target_from_pose(pose(2 * half))
    assert target.rotation == pytest.approx((math.cos(half), math.sin(half), 0, 0))
    assert target.z == 0.025


@pytest.mark.parametrize("bad", [dict(x=0.25), dict(y=0.2), dict(z=0),
                                 dict(z=0.2), dict(x=math.nan), dict(angle=math.nan)])
def test_invalid_pose(bad):
    with pytest.raises(ValueError):
        target_from_pose(pose(**bad))


def test_bad_quaternion():
    obj = pose()
    obj.orientation.w = 0
    with pytest.raises(ValueError):
        target_from_pose(obj)


@pytest.mark.parametrize("color", BOXES)
def test_bin(color):
    cx, cy = BOXES[color]
    points = {drop_point(color, i) for i in range(4)}
    assert len(points) == 4
    for x, y, z in points:
        assert abs(x - cx) + 0.05 < 0.14
        assert abs(y - cy) + 0.05 < 0.19
        assert z == TRANSPORT_Z
    with pytest.raises(RuntimeError):
        drop_point(color, 4)


def test_largest_first():
    assert choose(lambda _: [pose(x=0.12), pose()])[1].x == 0.12


class FakeRobot:
    def __init__(self, colors, grasps):
        self.colors = list(colors)
        self.grasps = iter(grasps)
        self.moves = []
        self.widths = []
        self.queries = []

    def move(self, *args):
        self.moves.append(args)

    def grip(self, width):
        self.widths.append(width)
        if width == 0 and next(self.grasps):
            self.colors.remove(self.queries[-1])
            return True
        return False

    def detect(self, color):
        assert self.moves[-1] == HOME
        self.queries.append(color)
        return [pose(0.6)] if color in self.colors else []


def test_full_run():
    robot = FakeRobot(["blue", "red"] * 4, [True] * 8)
    assert run(robot) == {"red": 4, "blue": 4}
    drops = [m[:3] for m in robot.moves if abs(m[0]) > 0.25]
    assert drops == [drop_point(c, i) for c in ("red", "blue") for i in range(4)]
    drop_indices = [i for i, move in enumerate(robot.moves) if abs(move[0]) > 0.25]
    for i in drop_indices:
        # Gleicher Wegpunkt und gleiche Orientierung wie vor der Ablage.
        assert robot.moves[i + 1] == robot.moves[i - 1]
        assert robot.moves[i + 2] == HOME
    assert robot.queries[-2:] == ["red", "blue"]


def test_retry_and_once():
    robot = FakeRobot(["red", "blue"], [False, True])
    assert run(robot, once=True) == {"red": 1, "blue": 0}
    assert robot.queries == ["red", "red"]
    assert robot.widths == [0.085, 0, 0.085, 0, 0.085]
    assert robot.moves[3][2] == TRANSPORT_Z
    assert robot.moves[4] == robot.moves[-1] == HOME
    assert robot.moves[2][3] == target_from_pose(pose(0.6)).rotation


def test_abort_after_three_misses():
    robot = FakeRobot(["red"], [False] * 3)
    with pytest.raises(RuntimeError, match="Fehlgriffe"):
        run(robot)
    assert robot.moves[-1] == HOME
    assert robot.widths[-1] == 0.085


def test_empty():
    robot = FakeRobot([], [])
    assert run(robot) == {"red": 0, "blue": 0}
    assert robot.moves == [HOME]
