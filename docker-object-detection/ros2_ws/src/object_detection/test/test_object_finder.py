"""Tests für find_objects mit künstlich gemalten Masken."""
import cv2
import numpy as np
import pytest

from object_detection.object_finder import find_objects

HEIGHT, WIDTH = 480, 640  # Größe des Kamerabilds


@pytest.fixture
def empty_mask():
    """Schwarze Maske in Kamerabildgröße: noch kein Pixel hat die Farbe."""
    return np.zeros((HEIGHT, WIDTH), dtype=np.uint8)


def test_finds_two_objects_with_their_centres(empty_mask):
    # Kreis um (200, 150) mit Radius 20 (Fläche ~1250 px)
    cv2.circle(empty_mask, (200, 150), 20, 255, thickness=-1)
    # Rechteck von (400, 300) bis (440, 340): Mitte (420, 320), Fläche ~1600 px
    cv2.rectangle(empty_mask, (400, 300), (440, 340), 255, thickness=-1)

    objects = find_objects(empty_mask)

    assert len(objects) == 2
    # Größtes Objekt zuerst: das Rechteck, dann der Kreis
    (u_rect, v_rect, area_rect, _), (u_circle, v_circle, area_circle, _) = objects
    assert u_rect == pytest.approx(420, abs=1)
    assert v_rect == pytest.approx(320, abs=1)
    assert u_circle == pytest.approx(200, abs=1)
    assert v_circle == pytest.approx(150, abs=1)
    assert area_rect > area_circle


def test_ignores_crumbs_smaller_than_min_area(empty_mask):
    # Winziger Fleck (Radius 2, Fläche ~12 px) wie die Krümel in der echten Maske
    cv2.circle(empty_mask, (300, 200), 2, 255, thickness=-1)

    assert find_objects(empty_mask) == []


def test_min_area_is_adjustable(empty_mask):
    # Derselbe Krümel wird gefunden, wenn die Mindestfläche kleiner ist als er
    cv2.circle(empty_mask, (300, 200), 2, 255, thickness=-1)

    assert len(find_objects(empty_mask, min_area=5)) == 1


def test_empty_mask_gives_no_objects(empty_mask):
    assert find_objects(empty_mask) == []


def test_corners_of_rotated_square(empty_mask):
    # Um 45° gedrehtes Quadrat (Raute) mit Mitte (300, 240) und halber Diagonale 40 px
    expected = np.array([[300, 200], [340, 240], [300, 280], [260, 240]])
    cv2.fillPoly(empty_mask, [expected.astype(np.int32)], 255)

    (_, _, _, corners), = find_objects(empty_mask)

    assert corners.shape == (4, 2)
    # Reihenfolge der Ecken ist nicht festgelegt: Zu jeder echten Ecke muss es eine
    # gefundene Ecke in höchstens 2 px Abstand geben
    for corner in expected:
        distances = np.linalg.norm(corners - corner, axis=1)
        assert distances.min() < 2.0
