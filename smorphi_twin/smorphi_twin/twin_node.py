"""Make the Gazebo robot follow the real robot (closed-loop velocity follower).

Reads /<real_ns>/odom and /<sim_ns>/odom, publishes /<sim_ns>/cmd_vel:
    v_world = v_real_world + kp_lin * (p_real - p_sim)
    wz      = wz_real      + kp_ang * wrap(yaw_real - yaw_sim)
then rotates v_world into the sim robot's frame. Both poses are compared in their own odom frames
(both start at 0,0,0). If real odometry is older than `stale_timeout`, nothing is published and the
sim watchdog stops the sim robot.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def yaw_of(odom):
    q = odom.pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class TwinNode(Node):

    def __init__(self):
        super().__init__('twin_node')
        real_ns = self.declare_parameter('real_ns', 'real').value
        sim_ns = self.declare_parameter('sim_ns', 'sim').value
        self.kp_lin = self.declare_parameter('kp_lin', 2.0).value
        self.kp_ang = self.declare_parameter('kp_ang', 2.0).value
        self.stale = self.declare_parameter('stale_timeout', 0.5).value
        rate = self.declare_parameter('rate', 50.0).value

        self.real = None
        self.real_time = None
        self.sim = None
        self.create_subscription(Odometry, f'/{real_ns}/odom', self.on_real, qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/{sim_ns}/odom', self.on_sim, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, f'/{sim_ns}/cmd_vel', 10)
        self.create_timer(1.0 / rate, self.tick)
        self.create_timer(2.0, self.report)
        self.get_logger().info(f'/{sim_ns} follows /{real_ns}')

    def on_real(self, msg):
        self.real = msg
        self.real_time = self.get_clock().now()

    def on_sim(self, msg):
        self.sim = msg

    def tick(self):
        if self.real is None or self.sim is None:
            return
        if (self.get_clock().now() - self.real_time).nanoseconds * 1e-9 > self.stale:
            return  # real robot silent -> sim watchdog stops the sim robot

        r, s = self.real, self.sim
        yr, ys = yaw_of(r), yaw_of(s)
        # Real robot velocity (body frame) -> world (odom) frame.
        vx_b, vy_b = r.twist.twist.linear.x, r.twist.twist.linear.y
        vx_w = vx_b * math.cos(yr) - vy_b * math.sin(yr)
        vy_w = vx_b * math.sin(yr) + vy_b * math.cos(yr)
        # Add position correction.
        vx_w += self.kp_lin * (r.pose.pose.position.x - s.pose.pose.position.x)
        vy_w += self.kp_lin * (r.pose.pose.position.y - s.pose.pose.position.y)
        # World -> sim body frame.
        cmd = Twist()
        cmd.linear.x = vx_w * math.cos(ys) + vy_w * math.sin(ys)
        cmd.linear.y = -vx_w * math.sin(ys) + vy_w * math.cos(ys)
        cmd.angular.z = r.twist.twist.angular.z + self.kp_ang * wrap(yr - ys)
        self.pub.publish(cmd)

    def report(self):
        if self.real is None or self.sim is None:
            self.get_logger().info('waiting for odometry: real=%s sim=%s' % (self.real is not None, self.sim is not None))
            return
        r, s = self.real.pose.pose.position, self.sim.pose.pose.position
        err = math.hypot(r.x - s.x, r.y - s.y)
        yerr = math.degrees(wrap(yaw_of(self.real) - yaw_of(self.sim)))
        self.get_logger().debug(f'twin error: {err * 100:.1f} cm, {yerr:+.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = TwinNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
