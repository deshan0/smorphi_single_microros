"""Odometry accuracy test: drive a fixed move and report what odometry thinks happened.

Compare the printed numbers with what you measure on the floor (tape marks).

  ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=straight -p distance:=1.0
  ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=strafe   -p distance:=0.5
  ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=rotate   -p angle_deg:=360

straight / strafe: drive along body x / y until odometry says `distance`, holding the start heading.
rotate:            spin on the spot until the *unwrapped* odometry yaw has changed by `angle_deg`.
Speeds: `speed` (m/s, default 0.10) and `turn_speed` (rad/s, default 0.6). Ends with a slow P-stop.
Result is printed in the start frame (x forward, y left) and, if `log_file` is set, appended as CSV.

For the turn-rate factor: if the robot really turned θ_real while odometry says θ_odom, the effective
(lx + ly) is (lx + ly) * θ_odom / θ_real  (odometry yaw rate is r / (4 (lx + ly)) * Σ signed wheel speeds).
"""
import csv
import math
import os
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data

from .common import clamp, wrap, yaw_of


class OdomTest(Node):

    def __init__(self):
        super().__init__('odom_test')
        any_type = ParameterDescriptor(dynamic_typing=True)    # accept 360 as well as 360.0

        def p(name, default):
            return self.declare_parameter(name, default, any_type)

        def num(name, default):
            return float(p(name, default).value)

        self.test = p('test', 'straight').value
        self.distance = num('distance', 1.0)
        self.angle = math.radians(num('angle_deg', 360.0))
        self.speed = num('speed', 0.10)
        self.turn_speed = num('turn_speed', 0.6)
        self.kp_yaw = num('kp_yaw', 2.0)
        self.log_file = p('log_file', '').value
        self.note = p('note', '').value
        if self.test not in ('straight', 'strafe', 'rotate'):
            raise ValueError(f'unknown test "{self.test}" (straight | strafe | rotate)')

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.odom = None
        self.start = None          # (x, y, yaw)
        self.unwrapped = 0.0       # accumulated yaw change for rotate
        self.last_yaw = None
        self.t0 = None
        self.done = False
        self.settle_until = None
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'Waiting for odom ({self.resolve_topic_name("odom")}) ...')

    def on_odom(self, msg):
        self.odom = msg
        self.odom_time = time.monotonic()
        yaw = yaw_of(msg.pose.pose.orientation)
        if self.last_yaw is not None:
            self.unwrapped += wrap(yaw - self.last_yaw)
        self.last_yaw = yaw

    def rel_pose(self):
        p = self.odom.pose.pose
        x0, y0, th0 = self.start
        dx, dy = p.position.x - x0, p.position.y - y0
        c, s = math.cos(th0), math.sin(th0)
        return c * dx + s * dy, -s * dx + c * dy, self.unwrapped

    def tick(self):
        if self.odom is None or self.done:
            return
        if self.start is None:
            p = self.odom.pose.pose
            self.start = (p.position.x, p.position.y, yaw_of(p.orientation))
            self.unwrapped = 0.0
            self.t0 = time.monotonic()
            self.get_logger().info(f'Start: {self.test}; robot pose recorded, driving now')
            return

        if time.monotonic() - self.odom_time > 0.5:
            self.get_logger().error('Odometry lost: test aborted')
            self.cmd_pub.publish(Twist())
            self.done = True
            return
        if self.settle_until is not None:
            self.cmd_pub.publish(Twist())
            if time.monotonic() > self.settle_until:
                self.report()
            return

        x, y, dyaw = self.rel_pose()
        cmd = Twist()
        if self.test == 'rotate':
            remaining = self.angle - dyaw if self.angle >= 0 else dyaw - self.angle
            sign = 1.0 if self.angle >= 0 else -1.0
            if remaining <= math.radians(0.5):
                return self.finish()
            w = min(self.turn_speed, max(0.25, 2.0 * remaining))   # slow down over the last ~17 deg
            cmd.angular.z = sign * w
        else:
            along = x if self.test == 'straight' else y
            remaining = self.distance - along
            if remaining <= 0.002:
                return self.finish()
            v = min(self.speed, max(0.04, 1.5 * remaining))        # slow down over the last ~7 cm
            if self.test == 'straight':
                cmd.linear.x = v
                cmd.linear.y = clamp(-2.0 * y, 0.03)
            else:
                cmd.linear.y = v
                cmd.linear.x = clamp(-2.0 * x, 0.03)
            cmd.angular.z = clamp(-self.kp_yaw * dyaw, 0.3)
        self.cmd_pub.publish(cmd)

    def finish(self):
        self.cmd_pub.publish(Twist())
        self.duration = time.monotonic() - self.t0
        self.settle_until = time.monotonic() + 1.0   # let the robot stop, odometry catch up

    def report(self):
        self.done = True
        x, y, dyaw = self.rel_pose()
        deg = math.degrees(dyaw)
        self.get_logger().info(
            f'RESULT {self.test}: odom says x={x * 100:+.1f} cm, y={y * 100:+.1f} cm, '
            f'yaw={deg:+.1f} deg, time {self.duration:.1f} s')
        self.get_logger().info('Now measure the real end pose on the floor and compare.')
        if self.log_file:
            path = os.path.expanduser(self.log_file)
            new = not os.path.exists(path)
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            with open(path, 'a', newline='') as f:
                w = csv.writer(f)
                if new:
                    w.writerow(['wall_time', 'test', 'distance_m', 'angle_deg', 'speed', 'turn_speed',
                                'odom_x_cm', 'odom_y_cm', 'odom_yaw_deg', 'duration_s', 'note'])
                rot = self.test == 'rotate'
                w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), self.test, '' if rot else self.distance,
                            round(math.degrees(self.angle), 1) if rot else '', self.speed, self.turn_speed,
                            round(x * 100, 2), round(y * 100, 2), round(deg, 2),
                            round(self.duration, 2), self.note])
            self.get_logger().info(f'Appended to {path}')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C -> we still send a stop
    node = OdomTest()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.cmd_pub.publish(Twist())
                time.sleep(0.02)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
