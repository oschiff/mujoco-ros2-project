"""ROS-2-Anbindung der MuJoCo-Sortierung."""
import argparse
import time

from action_msgs.msg import GoalStatus
from mujoco_sim_msgs.action import MoveToPose  # type: ignore
from mujoco_sim_msgs.srv import MoveGripper  # type: ignore
from object_detection_msgs.srv import DetectObjects  # type: ignore
import rclpy
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args

from .planner import BOXES, MAX_ATTEMPTS, run

STARTUP_TIMEOUT = 60.0


class Robot:
    """Connect the sorting logic to the ROS services and action server."""

    def __init__(self, node):
        """Create the ROS clients and wait until all servers are available."""
        self.node = node
        self.motion = ActionClient(node, MoveToPose, '/mj/move_to_pose')
        self.gripper = node.create_client(MoveGripper, '/mj/move_gripper')
        self.detection = {
            color: node.create_client(DetectObjects, f'/detect_{color}_object')
            for color in BOXES
        }
        if not self.motion.wait_for_server(timeout_sec=STARTUP_TIMEOUT):
            raise RuntimeError('Bewegungsserver nicht erreichbar')
        for client in (self.gripper, *self.detection.values()):
            if not client.wait_for_service(timeout_sec=STARTUP_TIMEOUT):
                raise RuntimeError(f'Service nicht erreichbar: {client.srv_name}')

    def wait(self, future, description, timeout=5.0):
        """Process ROS callbacks until the future completes or times out."""
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not rclpy.ok():
            raise RuntimeError('ROS beendet')
        if not future.done():
            raise TimeoutError(f'{description}: Zeitlimit überschritten')
        result = future.result()
        if result is None:
            raise RuntimeError(f'{description}: kein Ergebnis erhalten')
        return result

    def move(self, x, y, z, rotation=(1.0, 0.0, 0.0, 0.0)):
        """Send a MoveToPose goal, retry rejections and wait for the result."""
        goal = MoveToPose.Goal()
        goal.target_pose.header.frame_id = 'world'
        pose = goal.target_pose.pose
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        q = pose.orientation
        q.x, q.y, q.z, q.w = rotation
        for attempt in range(MAX_ATTEMPTS):
            handle = self.wait(self.motion.send_goal_async(goal), 'Zielannahme')
            if handle.accepted:
                break
            self.node.get_logger().warning(f'Ziel abgelehnt, Versuch {attempt + 1}')
            time.sleep(0.3)
        else:
            raise RuntimeError('Bewegungsauftrag dreimal abgelehnt')

        result = handle.get_result_async()
        try:
            reply = self.wait(result, 'Bewegung', 30.0)
        except TimeoutError:
            self.wait(handle.cancel_goal_async(), 'Abbruchanfrage')
            reply = self.wait(result, 'Abbruchbestätigung')
        if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.success:
            raise RuntimeError(f'Bewegung fehlgeschlagen: {reply.result.message}')

    def grip(self, width):
        """Call /mj/move_gripper and return whether an object is grasped."""
        request = MoveGripper.Request()
        request.width = width
        deadline = time.monotonic() + STARTUP_TIMEOUT
        waiting_logged = False
        while True:
            reply = self.wait(self.gripper.call_async(request), 'Greifer')
            if reply.success:
                return reply.object_grasped
            if reply.message != 'no gripper state received from the simulation':
                raise RuntimeError(f'Greiferbefehl fehlgeschlagen: {reply.message}')
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('MuJoCo liefert keinen Greiferzustand')
            if not waiting_logged:
                self.node.get_logger().info('Warte auf den Greiferzustand von MuJoCo')
                waiting_logged = True
            time.sleep(min(0.5, remaining))

    def detect(self, color):
        """Query the detection until a newer camera image yields the poses."""
        # Erst nach der Home-Fahrt einen Referenzzeitstempel abfragen.
        client = self.detection[color]
        deadline = time.monotonic() + STARTUP_TIMEOUT
        reference = None
        timeouts = 0
        while time.monotonic() < deadline:
            future = client.call_async(DetectObjects.Request())
            try:
                reply = self.wait(future, 'Erkennung')
            except TimeoutError:
                future.cancel()
                timeouts += 1
                if timeouts >= MAX_ATTEMPTS:
                    raise
                continue
            if reply.success:
                header = reply.objects.header
                if header.frame_id != 'world':
                    raise RuntimeError('Objektposen liegen nicht im Frame world')
                stamp = (header.stamp.sec, header.stamp.nanosec)
                if reference is None:
                    reference = stamp
                elif stamp > reference:
                    return reply.objects.poses
            time.sleep(0.2)
        raise TimeoutError('Kein aktuelles Kamerabild in Home-Pose')


def main():
    """Start the planning node and run the sorting sequence."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--once', action='store_true', help='Nur ein Objekt sortieren')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('planning_node')
    try:
        counts = run(Robot(node), once=args.once)
        print(f'Abgelegt: {counts}')
    except (RuntimeError, ValueError, TimeoutError) as error:
        raise SystemExit(f'Sortierung abgebrochen: {error}') from None
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
