"""Common safety behaviour of the motion nodes (goto_point, path_follower).

The current task is cancelled, and never resumed, when
  - odometry stops for `odom_timeout` s (Wi-Fi or agent lost), or the pose jumps (robot restarted, odometry reset)
  - somebody else publishes on cmd_vel (e.g. teleop, including its stop key): the other command wins
  - a stop is requested: /<ns>/stop or /stop_all (std_msgs/Bool, true = stop). New tasks are refused until released.
  - a position correction moves the target by more than `max_correction` m or `max_correction_yaw` rad

Goals and paths stay in the frame they were sent in, and the latest transform to the odom frame is applied on every
control step, so an external position source (publishing world -> <ns>/odom) can correct the drive.
"""
from collections import deque
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from .common import transform_2d, wrap, yaw_of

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
        self.max_correction = number(self, 'max_correction', 0.5)                        # m
        self.max_correction_yaw = number(self, 'max_correction_yaw', math.radians(45))   # rad
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.source = None   # frame of the current task, if its transform must be followed
        self.tf = None       # last transform from that frame to the odom frame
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

    def task_frame(self, frame, what):
        """For a new goal or path sent in `frame`: (transform to odom or None, frame to keep following or None).

        Returns None if it can't be transformed. Waits up to 0.5 s, so only call it when a task arrives.
        """
        odom_frame = self.odom.header.frame_id
        if not frame or frame == odom_frame:
            return None, None
        try:
            tf = self.tf_buffer.lookup_transform(odom_frame, frame, Time(), timeout=Duration(seconds=0.5))
        except TransformException as e:
            self.get_logger().error(f'Cannot transform {what} from {frame} to {odom_frame}: {e}')
            return None
        # A frame below our odom frame moves with the robot: following it, the robot would chase its own goal.
        return tf, None if self.below(frame, (odom_frame, self.odom.child_frame_id)) else frame

    def below(self, frame, roots):
        """Is `frame` one of `roots`, or a descendant of one in the TF tree?"""
        tree = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
        seen = set()
        while frame and frame not in seen:
            if frame in roots:
                return True
            seen.add(frame)
            frame = (tree.get(frame) or {}).get('parent')
        return False

    def correct(self, target):
        """Fetch the latest transform of the task's frame, without waiting. True if it changed.

        `target` = (x, y, yaw) in that frame: what the robot is steering for now. The last and the new transform
        are compared there, because that is how far the robot would suddenly have to move. (Comparing the raw
        translations would measure at the frame's origin, far from the robot; comparing at the robot would miss
        how much a heading correction swings a distant goal.)
        A too large step cancels the task. Without new data the last transform stays: drive on odometry.
        """
        if self.source is None:
            return False
        try:
            tf = self.tf_buffer.lookup_transform(self.odom.header.frame_id, self.source, Time())
        except TransformException:
            return False
        if tf.transform == self.tf.transform:
            return False
        ax, ay, ayaw = transform_2d(self.tf, *target)
        bx, by, byaw = transform_2d(tf, *target)
        shift, turn = math.hypot(bx - ax, by - ay), abs(wrap(byaw - ayaw))
        if shift > self.max_correction or turn > self.max_correction_yaw:
            self.cancel(f'position correction too large: the target moved {shift:.2f} m and '
                        f'{math.degrees(turn):.0f} deg at once. Check the position source, then send it again')
            return False
        self.tf = tf
        return True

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
