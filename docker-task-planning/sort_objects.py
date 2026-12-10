"""Sortiere rote und blaue Objekte in der MuJoCo-Simulation."""
import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

from mujoco_sim_msgs.action import MoveToPose
from mujoco_sim_msgs.srv import MoveGripper
from object_detection_msgs.srv import DetectObjects

STARTUP_TIMEOUT = 60.0
TRANSPORT_Z = 0.200
BOXES = {"red": (-0.400, 0.450), "blue": (0.400, 0.450)}


def wait_for_result(node, future, description, timeout=5.0):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError(f"{description}: Zeitlimit überschritten")
    return future.result()


def move_to(node, client, x, y, z):
    goal = MoveToPose.Goal()
    goal.target_pose.header.frame_id = "world"
    pose = goal.target_pose.pose
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.x = 1.0
    pose.orientation.w = 0.0

    handle = wait_for_result(node, client.send_goal_async(goal), "Zielannahme")
    if not handle.accepted:
        raise RuntimeError("Bewegungsauftrag abgelehnt")
    try:
        reply = wait_for_result(node, handle.get_result_async(), "Bewegung", 30.0)
    except TimeoutError:
        wait_for_result(node, handle.cancel_goal_async(), "Abbruchanfrage")
        raise
    if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.success:
        raise RuntimeError(f"Bewegung fehlgeschlagen: {reply.result.message}")


def move_gripper(node, client, width):
    request = MoveGripper.Request()
    request.width = width
    reply = wait_for_result(node, client.call_async(request), "Greifer")
    if not reply.success:
        raise RuntimeError(f"Greiferbefehl fehlgeschlagen: {reply.message}")
    return reply


def detect(node, client, *, wait_for_camera=False):
    deadline = time.monotonic() + STARTUP_TIMEOUT if wait_for_camera else None
    while True:
        reply = wait_for_result(node, client.call_async(DetectObjects.Request()), "Erkennung")
        if reply.success:
            if reply.objects.header.frame_id != "world":
                raise RuntimeError("Objektposen liegen nicht im Frame world")
            return reply.objects
        if deadline is None or time.monotonic() >= deadline:
            raise RuntimeError("Objekterkennung hat keine Kameradaten")
        time.sleep(0.5)


def image_stamp(objects):
    stamp = objects.header.stamp
    return stamp.sec, stamp.nanosec


def next_image(node, client, previous_stamp):
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        objects = detect(node, client)
        if image_stamp(objects) > previous_stamp:
            return objects
        time.sleep(0.1)
    raise RuntimeError("Kein neues Kamerabild nach der Ablage")


def sort_objects(node, once):
    motion = ActionClient(node, MoveToPose, "/mj/move_to_pose")
    gripper = node.create_client(MoveGripper, "/mj/move_gripper")
    detection = {
        color: node.create_client(DetectObjects, f"/detect_{color}_object")
        for color in BOXES
    }
    if not motion.wait_for_server(timeout_sec=STARTUP_TIMEOUT):
        raise RuntimeError("Bewegungsserver nicht erreichbar")
    for name, client in [("Greifer", gripper), *detection.items()]:
        if not client.wait_for_service(timeout_sec=STARTUP_TIMEOUT):
            raise RuntimeError(f"Service nicht erreichbar: {name}")

    detect(node, detection["red"], wait_for_camera=True)
    previous_stamp = (-1, 0)
    while rclpy.ok():
        for color, client in detection.items():
            objects = next_image(node, client, previous_stamp)
            if objects.poses:
                break
        else:
            print("Keine roten oder blauen Objekte im Suchbereich.")
            return

        point = objects.poses[0].position
        if not all(math.isfinite(value) for value in (point.x, point.y, point.z)):
            raise RuntimeError("Objektposition enthält ungültige Zahlen")
        if not 0.0 < point.z < TRANSPORT_Z:
            raise RuntimeError(f"Greifhöhe außerhalb des Bereichs: {point.z:.3f} m")

        print(f"{color}: x={point.x:.3f}, y={point.y:.3f}, z={point.z:.3f} m")
        move_gripper(node, gripper, 0.085)
        move_to(node, motion, point.x, point.y, TRANSPORT_Z)
        move_to(node, motion, point.x, point.y, point.z)
        if not move_gripper(node, gripper, 0.0).object_grasped:
            raise RuntimeError(f"Kein Objekt gegriffen: {color}")
        move_to(node, motion, point.x, point.y, TRANSPORT_Z)
        box_x, box_y = BOXES[color]
        move_to(node, motion, box_x, box_y, TRANSPORT_Z)
        if move_gripper(node, gripper, 0.085).object_grasped:
            raise RuntimeError("Der Greifer meldet das Objekt weiterhin als gegriffen")
        print(f"{color}: abgelegt")
        if once:
            return

        # Erst ein Bild verwenden, das neuer ist als das direkt nach der Ablage.
        previous_stamp = image_stamp(detect(node, client))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--once", action="store_true", help="Nur ein Objekt sortieren")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("sort_objects")
    try:
        sort_objects(node, args.once)
    except (RuntimeError, TimeoutError) as error:
        raise SystemExit(f"Sortierung abgebrochen: {error}") from None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
