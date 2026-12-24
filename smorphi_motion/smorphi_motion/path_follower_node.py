"""Holonomic path follower (carrot / pure-pursuit style).

Subscribes  <path_topic> (nav_msgs/Path, default /path, any frame known to TF)
            odom         (nav_msgs/Odometry, relative -> /<ns>/odom)
Publishes   cmd_vel      (geometry_msgs/Twist), only while following
            path_done    (std_msgs/Bool) at the end

Position: drive at `cruise` speed toward a carrot point `lookahead` metres ahead on the path,
slowing down by the remaining distance *along the path* (closed shapes end where they start),
then stop on the last pose with a P-controller.
Heading: follows the orientation stored in each path pose (shape_publisher sets fixed or tangent).
At the end it logs the cross-track error (max and RMS) for evaluation.
A new /goal_pose cancels the path.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from .common import clamp, clamp_norm, transform_2d, wrap, world_to_body, yaw_of


def seg_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')
        p = self.declare_parameter
        self.cruise = p('cruise', 0.10).value        # m/s
        self.lookahead = p('lookahead', 0.08).value  # m
        self.kp_lin = p('kp_lin', 1.5).value
        self.kp_ang = p('kp_ang', 2.0).value
        self.max_ang = p('max_ang', 0.8).value
        self.pos_tol = p('pos_tol', 0.02).value
        self.yaw_tol = p('yaw_tol', 0.05).value
        path_topic = p('path_topic', '/path').value
        goal_topic = p('goal_topic', '/goal_pose').value
        rate = p('rate', 20.0).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom = None
        self.path = None   # list of (x, y, yaw) in odom frame
        self.arc = []      # cumulative path length at each pose
        self.idx = 0
        self.errors = []
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.done_pub = self.create_publisher(Bool, 'path_done', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Path, path_topic, self.on_path, 10)
        self.create_subscription(PoseStamped, goal_topic, self.on_goal, 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_odom(self, msg):
        self.odom = msg

    def on_goal(self, _msg):
        if self.path is not None:
            self.get_logger().info('Goal received: path cancelled')
            self.stop()

    def on_path(self, msg):
        if self.odom is None:
            self.get_logger().warn('No odometry yet, path ignored')
            return
        if not msg.poses:
            self.get_logger().info('Empty path: stop')
            self.stop()
            return
        odom_frame = self.odom.header.frame_id
        tf = None
        if msg.header.frame_id and msg.header.frame_id != odom_frame:
            try:
                tf = self.tf_buffer.lookup_transform(odom_frame, msg.header.frame_id, Time(),
                                                     timeout=Duration(seconds=0.5))
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'Cannot transform path from {msg.header.frame_id} to {odom_frame}: {e}')
                return
        pts = []
        for ps in msg.poses:
            x, y, yaw = ps.pose.position.x, ps.pose.position.y, yaw_of(ps.pose.orientation)
            if tf is not None:
                x, y, yaw = transform_2d(tf, x, y, yaw)
            pts.append((x, y, yaw))
        self.arc = [0.0]
        for a, b in zip(pts, pts[1:]):
            self.arc.append(self.arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        self.path, self.idx, self.errors = pts, 0, []
        length = self.arc[-1]
        self.get_logger().info(f'Following path: {len(pts)} poses, {length:.2f} m, in {odom_frame}')

    def stop(self):
        self.path = None
        self.cmd_pub.publish(Twist())

    def tick(self):
        if self.path is None or self.odom is None:
            return
        pose = self.odom.pose.pose
        x, y, yaw = pose.position.x, pose.position.y, yaw_of(pose.orientation)
        pts, n = self.path, len(self.path)

        # Progress: closest point, searching only forward (handles paths that cross themselves).
        best, best_d = self.idx, float('inf')
        for i in range(self.idx, min(n, self.idx + 40)):
            d = math.hypot(pts[i][0] - x, pts[i][1] - y)
            if d < best_d:
                best, best_d = i, d
        self.idx = best
        if n > 1:
            i0 = min(self.idx, n - 2)
            self.errors.append(min(
                seg_distance(x, y, *pts[i0][:2], *pts[i0 + 1][:2]),
                seg_distance(x, y, *pts[max(i0 - 1, 0)][:2], *pts[i0][:2])))

        # Carrot: first point at least `lookahead` away, else the last point.
        c = self.idx
        while c < n - 1 and math.hypot(pts[c][0] - x, pts[c][1] - y) < self.lookahead:
            c += 1
        cx, cy, cyaw = pts[c]
        lx, ly, lyaw = pts[-1]
        d_end = math.hypot(lx - x, ly - y)
        remaining = self.arc[-1] - self.arc[self.idx] + best_d  # along the path, not straight line
        final = c == n - 1 and remaining < self.lookahead

        if final:
            eyaw = wrap(lyaw - yaw)
            if d_end < self.pos_tol and abs(eyaw) < self.yaw_tol:
                e = self.errors or [0.0]
                rms = math.sqrt(sum(v * v for v in e) / len(e))
                self.get_logger().info(
                    f'Path done. End error {d_end * 100:.1f} cm, {math.degrees(eyaw):+.1f} deg; '
                    f'cross-track max {max(e) * 100:.1f} cm, RMS {rms * 100:.1f} cm')
                self.stop()
                self.done_pub.publish(Bool(data=True))
                return
            vx_w, vy_w = clamp_norm(self.kp_lin * (lx - x), self.kp_lin * (ly - y), self.cruise)
            if d_end < self.pos_tol:
                vx_w = vy_w = 0.0
        else:
            dx, dy = cx - x, cy - y
            dn = math.hypot(dx, dy) or 1.0
            speed = min(self.cruise, self.kp_lin * remaining)  # slow down toward the end
            vx_w, vy_w = speed * dx / dn, speed * dy / dn
            eyaw = wrap(cyaw - yaw)

        cmd = Twist()
        cmd.linear.x, cmd.linear.y = world_to_body(vx_w, vy_w, yaw)
        cmd.angular.z = clamp(self.kp_ang * eyaw, self.max_ang)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
