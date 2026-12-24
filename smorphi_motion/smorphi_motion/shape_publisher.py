"""Publish a shape as nav_msgs/Path, starting at the robot's current pose, then exit.

    ros2 run smorphi_motion shape_publisher --ros-args -r __ns:=/sim -p shape:=square -p size:=0.4
    shapes: line | square | circle | figure8      heading: fixed (keep start heading) | tangent

Shapes are defined relative to the robot (x forward, y left) and transformed into its odom frame:
  line     forward `size` m
  square   side `size`: forward, left, back, right (with heading=fixed the robot strafes)
  circle   diameter `size`, counter-clockwise, centre on the robot's left
  figure8  two circles of diameter `size`: left one CCW, then right one CW
The path is published once the path follower is listening (transient local, so RViz shows it too).
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from .common import quat_from_yaw, wrap, yaw_of
from .motion_node import number


def densify(corners, step):
    pts = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        yaw = math.atan2(by - ay, bx - ax)
        pts += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n, yaw) for i in range(n)]
    last = corners[-1]
    pts.append((last[0], last[1], pts[-1][2] if pts else 0.0))
    return pts


def circle(r, step, ccw=True):
    n = max(12, int(2 * math.pi * r / step))
    s = 1.0 if ccw else -1.0
    out = []
    for i in range(n + 1):
        th = 2 * math.pi * i / n
        out.append((r * math.sin(th), s * r * (1 - math.cos(th)), s * th))
    return out


def make_shape(shape, size, step):
    if shape == 'line':
        return densify([(0, 0), (size, 0)], step)
    if shape == 'square':
        return densify([(0, 0), (size, 0), (size, size), (0, size), (0, 0)], step)
    if shape == 'circle':
        return circle(size / 2, step, ccw=True)
    if shape == 'figure8':
        return circle(size / 2, step, ccw=True) + circle(size / 2, step, ccw=False)[1:]
    raise ValueError(f'unknown shape {shape!r} (line, square, circle, figure8)')


class ShapePublisher(Node):

    def __init__(self):
        super().__init__('shape_publisher')
        self.shape = self.declare_parameter('shape', 'square').value
        self.size = number(self, 'size', 0.4)
        self.heading = self.declare_parameter('heading', 'fixed').value
        self.step = number(self, 'step', 0.02)
        topic = self.declare_parameter('path_topic', 'path').value
        self.odom = None
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, topic, qos)

    def on_odom(self, msg):
        self.odom = msg

    def follower_matched(self):
        # goto_point also subscribes to /path (to cancel goals), so look for the follower itself.
        subs = self.get_subscriptions_info_by_topic(self.pub.topic_name)
        return self.pub.get_subscription_count() > 0 and any(
            s.node_name == 'path_follower' and s.node_namespace == self.get_namespace() for s in subs)

    def build(self):
        o = self.odom
        x0, y0 = o.pose.pose.position.x, o.pose.pose.position.y
        yaw0 = yaw_of(o.pose.pose.orientation)
        c, s = math.cos(yaw0), math.sin(yaw0)
        path = Path()
        path.header.frame_id = o.header.frame_id
        path.header.stamp = self.get_clock().now().to_msg()
        for (px, py, pyaw) in make_shape(self.shape, self.size, self.step):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x0 + c * px - s * py
            ps.pose.position.y = y0 + s * px + c * py
            rel = pyaw if self.heading == 'tangent' else 0.0
            ps.pose.orientation = quat_from_yaw(wrap(yaw0 + rel))
            path.poses.append(ps)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = ShapePublisher()
    deadline = time.time() + 10.0
    while node.odom is None and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.odom is None:
        node.get_logger().error('No odometry received; is the robot namespace right (-r __ns:=/real or /sim)?')
        rclpy.try_shutdown()
        return
    path = node.build()
    # Discovery can be slow (e.g. DDS over Wi-Fi): wait until the path follower is matched.
    deadline = time.time() + 15.0
    while not node.follower_matched() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.follower_matched():
        node.get_logger().error('path_follower not found on the path topic after 15 s: is it running? Not sent.')
        node.destroy_node()
        rclpy.try_shutdown()
        return
    time.sleep(0.5)  # let the match complete on both sides
    node.pub.publish(path)
    node.get_logger().info(f'Published {node.shape} ({node.size} m, heading {node.heading}): '
                           f'{len(path.poses)} poses in {path.header.frame_id} '
                           f'to {node.pub.get_subscription_count()} subscriber(s)')
    end = time.time() + 3.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
