"""Common safety behaviour of the motion nodes (goto_point, path_follower).

The current task is cancelled, and never resumed, when
  - odometry stops for `odom_timeout` s (Wi-Fi or agent lost), or the pose jumps (robot restarted, odometry reset)
  - somebody else publishes on cmd_vel (e.g. teleop, including its stop key): the other command wins
  - a stop is requested: /<ns>/stop or /stop_all (std_msgs/Bool, true = stop). New tasks are refused until released.
"""
from collections import deque
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

from .common import wrap, yaw_of

HANDOVER = 0.2   # s after a new task in which commands still in flight from the previous one are ignored


def number(node, name, default):
    """Declare a float parameter that also accepts integers (size:=1)."""
    return float(node.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value)


def _key(t):
    return (t.linear.x, t.linear.y, t.angular.z)


class MotionNode(Node):

    def __init__(self, name):
        super().__init__(name)
        self.odom_timeout = number(self, 'odom_timeout', 0.5)
        self.odom = None
        self.odom_time = 0.0
        self.task_time = 0.0
        self.stops = {'stop': False, '/stop_all': False}
        self.sent = deque(maxlen=50)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        for topic in self.stops:
            self.create_subscription(Bool, topic, lambda msg, t=topic: self._on_stop(t, msg.data), 10)

    # ---- for subclasses ----
    def busy(self):
        raise NotImplementedError

    def clear(self):
        """Forget the current task."""
        raise NotImplementedError

    def can_start(self):
        if any(self.stops.values()):
            self.get_logger().warn('Stop is active, ignored. Release it by publishing false on the stop topic')
            return False
        if self.odom is None or self.odom_age() > self.odom_timeout:
            self.get_logger().warn('No current odometry, ignored')
            return False
        return True

    def started(self):
        self.task_time = time.monotonic()
        self.sent.clear()     # e.g. our own last stop command, which looks the same as a teleop stop

    def send(self, cmd):
        self.sent.append(_key(cmd))
        self.cmd_pub.publish(cmd)

    def finish(self):
        """End the task and stop the robot."""
        self.clear()
        self.send(Twist())

    def odom_ok(self):
        """Call at the start of every control step."""
        if self.odom_age() <= self.odom_timeout:
            return True
        self.cancel(f'no odometry for {self.odom_timeout:.1f} s')
        return False

    # ---- internals ----
    def odom_age(self):
        return time.monotonic() - self.odom_time

    def cancel(self, reason, stop=True):
        if not self.busy():
            return
        self.get_logger().warn(f'Cancelled: {reason}')
        self.clear()
        if stop:
            self.send(Twist())

    def _on_odom(self, msg):
        now = time.monotonic()
        if self.odom is not None:
            a, b, dt = self.odom.pose.pose, msg.pose.pose, now - self.odom_time
            dist = math.hypot(b.position.x - a.position.x, b.position.y - a.position.y)
            turn = abs(wrap(yaw_of(b.orientation) - yaw_of(a.orientation)))
            if dist > 0.1 + 0.5 * dt or turn > 0.5 + 5.0 * dt:   # faster than the robot can move
                self.cancel('the pose jumped (odometry reset?)')
        self.odom, self.odom_time = msg, now

    def _on_cmd(self, msg):
        if self.busy() and _key(msg) not in self.sent and time.monotonic() - self.task_time > HANDOVER:
            self.cancel('another node is publishing cmd_vel', stop=False)

    def _on_stop(self, topic, on):
        self.stops[topic] = on
        if on:
            self.cancel(f'stop requested on {topic}')


def run(node_class):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C: the context stays valid to send a stop
    node = node_class()

    def terminate(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # a second Ctrl+C must not interrupt the stop
        if node.busy():
            node.finish()
            time.sleep(0.1)   # let the message leave before the publisher is destroyed
        node.destroy_node()
        rclpy.try_shutdown()
