#!/usr/bin/env python3
"""Resets AMCL from AprilTags: the tag is ground truth for where the robot is.

Runs per camera robot, in its namespace, next to apriltag_ros (which publishes each
detected tag as a TF frame, "tag36h11:<id>", relative to the camera).

When the robot has been stopped for `still_time` and sees a tag listed in the site's
tags.yaml within `max_distance`, it averages `samples` detections into a robot pose,
compares that with AMCL's (map -> base_link), logs the difference, and publishes
the tag's pose on `initialpose` if AMCL is off by more than
`min_correction_m` / `min_correction_deg`. It corrects once per stop: the robot has
to move again before the next correction.

Only the tag's centre and the direction its face points are used, so this doesn't
depend on which way apriltag_ros orients the tag frame's x/y axes.
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

MOVING_LINEAR = 0.01   # m/s
MOVING_ANGULAR = 0.02  # rad/s


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rotate(q, v):
    """Rotates vector v by quaternion q."""
    x, y, z = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx = 2.0 * (q.y * z - q.z * y)
    ty = 2.0 * (q.z * x - q.x * z)
    tz = 2.0 * (q.x * y - q.y * x)
    return (x + q.w * tx + (q.y * tz - q.z * ty),
            y + q.w * ty + (q.z * tx - q.x * tz),
            z + q.w * tz + (q.x * ty - q.y * tx))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def robot_pose_from_tag(tag_in_base, tag_rotation, tag_x, tag_y, tag_yaw):
    """The robot's map pose (x, y, yaw) implied by one tag detection.

    tag_in_base: the tag centre in base_link (x, y, z); tag_rotation: the tag frame's
    orientation in base_link; tag_x/tag_y/tag_yaw: the tag's map pose from tags.yaml,
    where tag_yaw is the direction its face points.
    """
    tx, ty, _ = tag_in_base
    # The tag's face normal is its frame's z axis, one way or the other: take the
    # sign that points back toward the camera, since that's the side we can see.
    nx, ny, nz = rotate(tag_rotation, (0.0, 0.0, 1.0))
    if nx * tx + ny * ty > 0.0:
        nx, ny = -nx, -ny
    robot_yaw = angle_diff(tag_yaw, math.atan2(ny, nx))
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return (tag_x - (c * tx - s * ty), tag_y - (s * tx + c * ty), robot_yaw)


class TagLocalizer(Node):
    def __init__(self):
        super().__init__('tag_localizer')
        self.declare_parameter('tag_ids', [0])
        self.declare_parameter('tag_x', [0.0])
        self.declare_parameter('tag_y', [0.0])
        self.declare_parameter('tag_yaw', [0.0])
        self.declare_parameter('tag_frame_format', 'tag36h11:{id}')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_distance', 1.5)
        self.declare_parameter('still_time', 1.0)
        self.declare_parameter('samples', 10)
        self.declare_parameter('min_correction_m', 0.02)
        self.declare_parameter('min_correction_deg', 1.0)

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        fmt = p('tag_frame_format')
        self.tags = {
            int(i): (fmt.format(id=int(i)), x, y, yaw)
            for i, x, y, yaw in zip(p('tag_ids'), p('tag_x'), p('tag_y'), p('tag_yaw'))
        }
        self.map_frame = p('map_frame')
        self.base_frame = p('base_frame')
        self.max_distance = p('max_distance')
        self.still_time = p('still_time')
        self.needed = p('samples')
        self.min_m = p('min_correction_m')
        self.min_rad = math.radians(p('min_correction_deg'))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_timer(0.1, self.tick)

        self.last_moving = None   # when the robot last moved (None: no odom yet)
        self.corrected = False    # already corrected during this stop
        self.samples = []         # (x, y, yaw) from detections during this stop
        self.sample_tag = None
        self.get_logger().info(
            f'Watching for tags {sorted(self.tags)} (corrects AMCL when stopped in front of one)')

    def on_odom(self, msg):
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        if self.last_moving is None or math.hypot(v.x, v.y) > MOVING_LINEAR \
                or abs(w.z) > MOVING_ANGULAR:
            self.last_moving = self.get_clock().now()
            self.corrected = False
            self.samples = []

    def tick(self):
        if self.corrected or self.last_moving is None:
            return
        now = self.get_clock().now()
        if (now - self.last_moving).nanoseconds < self.still_time * 1e9:
            return

        detection = self.detect(now)
        if detection is None:
            return
        tag_id, pose, stamp = detection
        if tag_id != self.sample_tag:
            self.samples, self.sample_tag = [], tag_id
        self.samples.append(pose)
        if len(self.samples) >= self.needed:
            self.correct(tag_id, stamp)

    def detect(self, now):
        """The closest fresh, known tag in view: (id, robot pose it implies, stamp)."""
        best = None
        for tag_id, (frame, x, y, yaw) in self.tags.items():
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except TransformException:
                continue
            stamp = Time.from_msg(t.header.stamp)
            if (now - stamp).nanoseconds > 0.3e9:
                continue  # last seen a while ago, not in view now
            tr = t.transform.translation
            distance = math.hypot(tr.x, tr.y)
            if distance > self.max_distance or (best and distance >= best[0]):
                continue
            pose = robot_pose_from_tag(
                (tr.x, tr.y, tr.z), t.transform.rotation, x, y, yaw)
            best = (distance, tag_id, pose, t.header.stamp)
        return best[1:] if best else None

    def correct(self, tag_id, stamp):
        n = len(self.samples)
        x = sum(s[0] for s in self.samples) / n
        y = sum(s[1] for s in self.samples) / n
        yaw = math.atan2(sum(math.sin(s[2]) for s in self.samples),
                         sum(math.cos(s[2]) for s in self.samples))
        self.samples = []

        try:
            amcl = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as e:
            # Normal for the first few seconds, before AMCL is up. Not marked as
            # corrected, so the next round of samples tries again.
            self.get_logger().info(
                f'Tag {tag_id} seen, waiting for an AMCL pose to compare: {e}',
                throttle_duration_sec=5.0)
            return
        self.corrected = True
        a = amcl.transform
        off_m = math.hypot(a.translation.x - x, a.translation.y - y)
        off_rad = abs(angle_diff(yaw_of(a.rotation), yaw))
        summary = (f'tag {tag_id}: robot at ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f} deg); '
                   f'AMCL was off by {off_m * 100:.1f} cm, {math.degrees(off_rad):.1f} deg')
        if off_m < self.min_m and off_rad < self.min_rad:
            self.get_logger().info(summary + ', no reset needed')
            return

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = stamp
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.02 ** 2              # x: 2 cm
        msg.pose.covariance[7] = 0.02 ** 2              # y
        msg.pose.covariance[35] = math.radians(1.0) ** 2  # yaw: 1 deg
        self.pose_pub.publish(msg)
        self.get_logger().info(summary + ', AMCL reset to the tag')


def main():
    rclpy.init()
    node = TagLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
