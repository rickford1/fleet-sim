"""One robot's interface to the dispatcher.

This plays the role of an Open-RMF "fleet adapter": the dispatcher never talks
to Nav2 itself. It asks an adapter two things, "how far would you have to drive
to reach this pose?" and "go to this pose", and the adapter turns those into
Nav2 action calls on that robot's namespace. Swapping Nav2 for something else
(or for real hardware with a different interface) only touches this file.
"""
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient


class RobotAdapter:

    def __init__(self, node, name, home):
        self.node = node
        self.name = name
        self.home = home
        self._planner = ActionClient(node, ComputePathToPose, f'/{name}/compute_path_to_pose')
        self._navigator = ActionClient(node, NavigateToPose, f'/{name}/navigate_to_pose')
        # Bumped on every navigate() call. A result whose number no longer matches
        # belongs to a goal that a newer one replaced, and is ignored.
        self._nav_seq = 0

    def is_ready(self):
        """True once this robot's planner and navigator action servers are up."""
        return self._planner.server_is_ready() and self._navigator.server_is_ready()

    def estimate_cost(self, pose, callback):
        """Plans a path from the robot's current pose to `pose` without moving.

        Calls callback(metres) with the path length, or callback(None) if there is
        no path (target blocked, robot not localized yet, planner down).
        """
        goal = ComputePathToPose.Goal(goal=self._stamped(pose), use_start=False)

        def on_response(future):
            handle = future.result()
            if handle is None or not handle.accepted:
                callback(None)
                return
            handle.get_result_async().add_done_callback(on_result)

        def on_result(future):
            response = future.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED:
                callback(None)
                return
            callback(path_length(response.result.path))

        self._planner.send_goal_async(goal).add_done_callback(on_response)

    def navigate(self, pose, on_done):
        """Drives to `pose`, replacing whatever goal the robot had.

        Calls on_done(succeeded) when the robot arrives or gives up. If a later
        navigate() call replaces this goal first, on_done is never called.
        """
        self._nav_seq += 1
        seq = self._nav_seq
        goal = NavigateToPose.Goal(pose=self._stamped(pose))

        def on_response(future):
            if seq != self._nav_seq:
                return  # replaced; Nav2 preempts this goal with the newer one
            handle = future.result()
            if handle is None or not handle.accepted:
                on_done(False)
                return
            handle.get_result_async().add_done_callback(on_result)

        def on_result(future):
            if seq != self._nav_seq:
                return
            on_done(future.result().status == GoalStatus.STATUS_SUCCEEDED)

        self._navigator.send_goal_async(goal).add_done_callback(on_response)

    def _stamped(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        # A zero stamp tells Nav2 to use the latest transform.
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        msg.pose.orientation.z = math.sin(pose.yaw / 2.0)
        msg.pose.orientation.w = math.cos(pose.yaw / 2.0)
        return msg


def path_length(path):
    points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    return sum(math.hypot(x2 - x1, y2 - y1)
               for (x1, y1), (x2, y2) in zip(points, points[1:]))
