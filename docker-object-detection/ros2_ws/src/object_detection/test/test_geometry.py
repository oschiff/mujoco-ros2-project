"""Tests für die Koordinatenumrechnungen in geometry.py."""
import numpy as np
import pytest

from object_detection.geometry import (
    SEARCH_X_MAX,
    SEARCH_X_MIN,
    SEARCH_Y_MAX,
    SEARCH_Y_MIN,
    camera_to_world,
    edge_angle,
    is_within_search_area,
    pixel_to_camera,
    quaternion_to_matrix,
    z_rotation_to_quaternion,
)

# Realistische Intrinsik einer 640 x 480-Kamera
FX = FY = 500.0
CX, CY = 320.0, 240.0
DEPTH = 1.5  # m


def test_principal_point_lies_on_optical_axis():
    # Das Pixel im Bildhauptpunkt liegt genau auf der optischen Achse: nur z, kein x/y
    point = pixel_to_camera(CX, CY, DEPTH, FX, FY, CX, CY)

    np.testing.assert_allclose(point, [0.0, 0.0, DEPTH])


def test_pixel_fx_to_the_right_gives_45_degrees():
    # fx Pixel rechts vom Hauptpunkt: Sehstrahl unter 45°, seitlicher Abstand = Tiefe
    point = pixel_to_camera(CX + FX, CY, DEPTH, FX, FY, CX, CY)

    np.testing.assert_allclose(point, [DEPTH, 0.0, DEPTH])


def test_pixel_above_principal_point_has_negative_y():
    # y zeigt im Kamera-Frame nach unten: ein Pixel oberhalb der Mitte hat y < 0
    point = pixel_to_camera(CX, CY - 100, DEPTH, FX, FY, CX, CY)

    np.testing.assert_allclose(point, [0.0, -100 / FY * DEPTH, DEPTH])


def test_identity_quaternion_gives_identity_matrix():
    # Quaternion (0, 0, 0, 1): Drehwinkel 0 -> keine Drehung
    np.testing.assert_allclose(quaternion_to_matrix(0.0, 0.0, 0.0, 1.0), np.eye(3), atol=1e-12)


def test_quaternion_90_degrees_about_z_turns_x_into_y():
    # 90° um z: w = cos(45°), (x, y, z) = (0, 0, 1) * sin(45°)
    rotation = quaternion_to_matrix(0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4))

    np.testing.assert_allclose(rotation @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(rotation @ [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(rotation @ [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], atol=1e-12)


def test_quaternion_is_normalized():
    # Ein doppelt so langes Quaternion beschreibt dieselbe Drehung
    np.testing.assert_allclose(
        quaternion_to_matrix(0.0, 0.0, 0.0, 2.0), np.eye(3), atol=1e-12)


def test_camera_to_world_without_rotation_only_translates():
    point = camera_to_world([1.0, 2.0, 3.0], np.eye(3), [10.0, 20.0, 30.0])

    np.testing.assert_allclose(point, [11.0, 22.0, 33.0])


def test_camera_to_world_rotates_then_translates():
    # Kamera um 90° um z gedreht und bei (1, 0, 0): ihre x-Achse zeigt in world nach +y
    rotation = quaternion_to_matrix(0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4))

    point = camera_to_world([2.0, 0.0, 0.0], rotation, [1.0, 0.0, 0.0])

    np.testing.assert_allclose(point, [1.0, 2.0, 0.0], atol=1e-12)


def test_is_within_search_area_inside():
    # Punkt innerhalb der Suchbereiche
    assert is_within_search_area([0.0, 0.5, 0.0])


def test_is_within_search_area_outside_x():
    # Punkt außerhalb der Suchbereiche in x-Richtung
    assert not is_within_search_area([-0.5, 0.5, 0.0])
    assert not is_within_search_area([0.5, 0.5, 0.0])


def test_is_within_search_area_outside_y():
    # Punkt außerhalb der Suchbereiche in y-Richtung
    assert not is_within_search_area([0.0, 0.1, 0.0])
    assert not is_within_search_area([0.0, 1.0, 0.0])


def test_is_within_search_area_boundary_is_outside():
    # Ein Punkt genau auf einer Grenze gehört nicht mehr zum Suchbereich
    assert not is_within_search_area([SEARCH_X_MIN, 0.5, 0.0])
    assert not is_within_search_area([SEARCH_X_MAX, 0.5, 0.0])
    assert not is_within_search_area([0.0, SEARCH_Y_MIN, 0.0])
    assert not is_within_search_area([0.0, SEARCH_Y_MAX, 0.0])


def test_z_rotation_zero_gives_identity_quaternion():
    # Drehwinkel 0: keine Drehung, also der Standardwert einer ROS-Pose
    np.testing.assert_allclose(z_rotation_to_quaternion(0.0), [0.0, 0.0, 0.0, 1.0], atol=1e-12)


def test_z_rotation_90_degrees_turns_x_into_y():
    # 90° gegen den Uhrzeigersinn: x-Achse zeigt danach nach +y, z-Achse bleibt
    rotation = quaternion_to_matrix(*z_rotation_to_quaternion(np.pi / 2))

    np.testing.assert_allclose(rotation @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(rotation @ [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], atol=1e-12)


def test_edge_along_x_has_angle_zero():
    assert edge_angle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]) == pytest.approx(0.0)


def test_edge_angle_does_not_depend_on_direction():
    # Dieselbe Kante in Gegenrichtung (atan2 gäbe 180°) liefert denselben Winkel
    assert edge_angle([1.0, 0.0, 0.0], [0.0, 0.0, 0.0]) == pytest.approx(0.0)


def test_edge_at_45_degrees():
    assert edge_angle([0.0, 0.0, 0.0], [1.0, 1.0, 0.0]) == pytest.approx(np.pi / 4)
    # Gegenrichtung: 45° - 180° = -135°, abgebildet auf 45°
    assert edge_angle([1.0, 1.0, 0.0], [0.0, 0.0, 0.0]) == pytest.approx(np.pi / 4)
