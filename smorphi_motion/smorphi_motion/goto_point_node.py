"""Holonomic go-to-point controller.

Subscribes  <goal_topic> (geometry_msgs/PoseStamped, default /goal_pose, any frame known to TF)
            odom         (nav_msgs/Odometry, relative -> /<ns>/odom)
Publishes   cmd_vel      (geometry_msgs/Twist, relative -> /<ns>/cmd_vel), only while a goal is active
            goal_reached (std_msgs/Bool) once per goal

Run in the robot's namespace:  ros2 run smorphi_motion goto_point --ros-args -r __ns:=/sim
A new /path cancels the goal (so goto_point and path_follower never fight over cmd_vel).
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


class GotoPoint(Node):

    def __init__(self):
        super().__init__('goto_point')
        p = self.declare_parameter
        self.kp_lin = p('kp_lin', 1.5).value
        self.kp_ang = p('kp_ang', 2.0).value
        self.max_lin = p('max_lin', 0.15).value      # m/s
        self.max_ang = p('max_ang', 0.8).value       # rad/s
        self.pos_tol = p('pos_tol', 0.02).value      # m
        self.yaw_tol = p('yaw_tol', 0.05).value      # rad (~3 deg)
        self.use_goal_yaw = p('use_goal_yaw', True).value
        goal_topic = p('goal_topic', '/goal_pose').value
        path_topic = p('path_topic', '/path').value
        rate = p('rate', 20.0).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom = None
        self.goal = None          # (x, y, yaw) in the odom frame
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.done_pub = self.create_publisher(Bool, 'goal_reached', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, goal_topic, self.on_goal, 10)
        self.create_subscription(Path, path_topic, self.on_path, 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_odom(self, msg):
        self.odom = msg

    def on_path(self, _msg):
        if self.goal is not None:
            self.get_logger().info('Path received: goal cancelled')
            self.stop()

    def on_goal(self, msg):
        if self.odom is None:
            self.get_logger().warn('No odometry yet, goal ignored')
            return
        odom_frame = self.odom.header.frame_id
        x, y = msg.pose.position.x, msg.pose.position.y
        yaw = yaw_of(msg.pose.orientation)
        if msg.header.frame_id and msg.header.frame_id != odom_frame:
            try:
                tf = self.tf_buffer.lookup_transform(odom_frame, msg.header.frame_id, Time(),
                                                     timeout=Duration(seconds=0.5))
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'Cannot transform goal from {msg.header.frame_id} to {odom_frame}: {e}')
                return
            x, y, yaw = transform_2d(tf, x, y, yaw)
        self.goal = (x, y, yaw)
        self.get_logger().info(f'New goal in {odom_frame}: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f} deg')

    def stop(self):
        self.goal = None
        self.cmd_pub.publish(Twist())

    def tick(self):
        if self.goal is None or self.odom is None:
            return
        pose = self.odom.pose.pose
        x, y, yaw = pose.position.x, pose.position.y, yaw_of(pose.orientation)
        gx, gy, gyaw = self.goal
        ex, ey = gx - x, gy - y
        dist = math.hypot(ex, ey)
        eyaw = wrap(gyaw - yaw) if self.use_goal_yaw else 0.0

        if dist < self.pos_tol and abs(eyaw) < self.yaw_tol:
            self.get_logger().info(f'Goal reached (error {dist * 100:.1f} cm, {math.degrees(eyaw):+.1f} deg)')
            self.stop()
            self.done_pub.publish(Bool(data=True))
            return

        vx_w, vy_w = clamp_norm(self.kp_lin * ex, self.kp_lin * ey, self.max_lin)
        if dist < self.pos_tol:
            vx_w = vy_w = 0.0  # only finish the rotation
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = world_to_body(vx_w, vy_w, yaw)
        cmd.angular.z = clamp(self.kp_ang * eyaw, self.max_ang)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = GotoPoint()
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
