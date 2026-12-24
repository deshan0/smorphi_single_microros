"""Forward cmd_vel to Gazebo with the same safety timeout as the real firmware.

Gazebo's VelocityControl keeps the last command forever. The real robot stops when no cmd_vel
arrives for 0.5 s, so this node republishes cmd_vel -> cmd_vel_gz at a fixed rate and sends zero
after the timeout. Speed limits match the firmware (wheel speed <= max_wheel_rad_s, scaled together).
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class CmdVelWatchdog(Node):

    def __init__(self):
        super().__init__('cmd_vel_watchdog')
        self.timeout = self.declare_parameter('timeout', 0.5).value
        rate = self.declare_parameter('rate', 50.0).value
        self.r = self.declare_parameter('wheel_radius', 0.030).value
        self.l = self.declare_parameter('half_lx', 0.035).value + self.declare_parameter('half_ly', 0.065).value
        self.max_w = self.declare_parameter('max_wheel_rad_s', 10.0).value
        self.last_cmd = Twist()
        self.last_time = None
        self.pub = self.create_publisher(Twist, 'cmd_vel_gz', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_cmd(self, msg):
        self.last_cmd = msg
        self.last_time = self.get_clock().now()

    def tick(self):
        out = Twist()
        if self.last_time is not None:
            age = (self.get_clock().now() - self.last_time).nanoseconds * 1e-9
            if age < self.timeout:
                vx, vy, wz = self.last_cmd.linear.x, self.last_cmd.linear.y, self.last_cmd.angular.z
                # Same limit as the firmware: scale all if the fastest wheel exceeds max_wheel_rad_s.
                peak = (abs(vx) + abs(vy) + self.l * abs(wz)) / self.r
                k = self.max_w / peak if peak > self.max_w else 1.0
                out.linear.x, out.linear.y, out.angular.z = vx * k, vy * k, wz * k
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
