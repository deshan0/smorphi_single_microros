"""One message for the main system: which robots are online, and where they think they are.

Publishes /fleet/status (diagnostic_msgs/DiagnosticArray) once per second, one status per robot:
  name = robot name, level = OK or STALE, values = x, y (m), yaw_deg (odom frame), vx, vy, wz, odom_age (s)
A robot is online while its odometry is younger than `timeout` s.
Newer firmware also sends /<name>/status: its values are added, and its warnings replace "online".
Two robots with the same name would drive together, so more than one odometry publisher is reported as an error.
"""
import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

STATUS_TIMEOUT = 3.0   # s, the robot sends its status once per second


class FleetStatus(Node):

    def __init__(self):
        super().__init__('fleet_status')
        self.robots = list(self.declare_parameter('robots', ['real']).value)
        self.timeout = self.declare_parameter('timeout', 1.0).value
        self.last = {}         # name -> (receive time, Odometry)
        self.robot_status = {}  # name -> (receive time, DiagnosticStatus)
        self.levels = {}
        self.pub = self.create_publisher(DiagnosticArray, '/fleet/status', 10)
        for name in self.robots:
            self.create_subscription(Odometry, f'/{name}/odom',
                                     lambda msg, n=name: self.on_odom(n, msg), qos_profile_sensor_data)
            self.create_subscription(DiagnosticStatus, f'/{name}/status',
                                     lambda msg, n=name: self.on_status(n, msg), qos_profile_sensor_data)
        self.create_timer(1.0, self.report)

    def on_odom(self, name, msg):
        self.last[name] = (time.monotonic(), msg)

    def on_status(self, name, msg):
        self.robot_status[name] = (time.monotonic(), msg)

    def status(self, name):
        st = DiagnosticStatus(name=name, hardware_id=name, level=DiagnosticStatus.STALE, message='offline')
        if name in self.last:
            t, o = self.last[name]
            age, q, p, v = time.monotonic() - t, o.pose.pose.orientation, o.pose.pose.position, o.twist.twist
            if age <= self.timeout:
                st.level, st.message = DiagnosticStatus.OK, 'online'
            values = {'x': p.x, 'y': p.y, 'yaw_deg': math.degrees(2.0 * math.atan2(q.z, q.w)),
                      'vx': v.linear.x, 'vy': v.linear.y, 'wz': v.angular.z, 'odom_age': age}
            st.values = [KeyValue(key=k, value=f'{x:.3f}') for k, x in values.items()]
        t, own = self.robot_status.get(name, (0.0, None))
        if own is not None and time.monotonic() - t <= STATUS_TIMEOUT:
            st.values.extend(own.values)
            if st.level == DiagnosticStatus.OK and own.level == DiagnosticStatus.WARN:
                st.level, st.message = own.level, own.message
        if self.count_publishers(f'/{name}/odom') > 1:
            st.level, st.message = DiagnosticStatus.ERROR, 'two robots use this name'
        return st

    def report(self):
        msg = DiagnosticArray(status=[self.status(n) for n in self.robots])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)
        for st in msg.status:
            if self.levels.get(st.name) != (st.level, st.message):
                self.levels[st.name] = (st.level, st.message)
                self.get_logger().info(f'{st.name}: {st.message}')


def main():
    rclpy.init()
    node = FleetStatus()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
