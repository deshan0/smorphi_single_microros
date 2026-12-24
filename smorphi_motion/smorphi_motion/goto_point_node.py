"""Holonomic go-to-point controller.

Subscribes  <goal_topic> (geometry_msgs/PoseStamped, default goal_pose -> /<ns>/goal_pose, any TF frame)
            odom         (nav_msgs/Odometry, relative -> /<ns>/odom)
Publishes   cmd_vel      (geometry_msgs/Twist, relative -> /<ns>/cmd_vel), only while a goal is active
            goal_reached (std_msgs/Bool) once per goal

Run in the robot's namespace:  ros2 run smorphi_motion goto_point --ros-args -r __ns:=/sim
A new path cancels the goal (so goto_point and path_follower never fight over cmd_vel).
Lost odometry, another cmd_vel publisher and stop requests cancel it too, see motion_node.py.
"""
import math

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from .common import clamp, clamp_norm, transform_2d, wrap, world_to_body, yaw_of
from .motion_node import MotionNode, number, run


class GotoPoint(MotionNode):

    def __init__(self):
        super().__init__('goto_point')
        p = self.declare_parameter

        def num(name, default):
            return number(self, name, default)

        self.kp_lin = num('kp_lin', 1.5)
        self.kp_ang = num('kp_ang', 2.0)
        self.max_lin = num('max_lin', 0.15)      # m/s
        self.max_ang = num('max_ang', 0.8)       # rad/s
        self.pos_tol = num('pos_tol', 0.02)      # m
        self.yaw_tol = num('yaw_tol', 0.05)      # rad (~3 deg)
        self.use_goal_yaw = p('use_goal_yaw', True).value
        goal_topic = p('goal_topic', 'goal_pose').value
        path_topic = p('path_topic', 'path').value
        rate = num('rate', 20.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal = None          # (x, y, yaw) in the odom frame
        self.done_pub = self.create_publisher(Bool, 'goal_reached', 10)
        self.create_subscription(PoseStamped, goal_topic, self.on_goal, 10)
        self.create_subscription(Path, path_topic, self.on_path, 10)
        self.create_timer(1.0 / rate, self.tick)

    def busy(self):
        return self.goal is not None

    def clear(self):
        self.goal = None

    def on_path(self, _msg):
        if self.goal is not None:
            self.get_logger().info('Path received: goal cancelled')
            self.clear()          # no stop command: path_follower takes over

    def on_goal(self, msg):
        if not self.can_start():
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
        self.started()
        self.get_logger().info(f'New goal in {odom_frame}: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f} deg')

    def tick(self):
        if self.goal is None or not self.odom_ok():
            return
        pose = self.odom.pose.pose
        x, y, yaw = pose.position.x, pose.position.y, yaw_of(pose.orientation)
        gx, gy, gyaw = self.goal
        ex, ey = gx - x, gy - y
        dist = math.hypot(ex, ey)
        eyaw = wrap(gyaw - yaw) if self.use_goal_yaw else 0.0

        if dist < self.pos_tol and abs(eyaw) < self.yaw_tol:
            self.get_logger().info(f'Goal reached (error {dist * 100:.1f} cm, {math.degrees(eyaw):+.1f} deg)')
            self.finish()
            self.done_pub.publish(Bool(data=True))
            return

        vx_w, vy_w = clamp_norm(self.kp_lin * ex, self.kp_lin * ey, self.max_lin)
        if dist < self.pos_tol:
            vx_w = vy_w = 0.0  # only finish the rotation
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = world_to_body(vx_w, vy_w, yaw)
        cmd.angular.z = clamp(self.kp_ang * eyaw, self.max_ang)
        self.send(cmd)


def main():
    run(GotoPoint)


if __name__ == '__main__':
    main()
