"""Wi-Fi / micro-ROS link check: odometry rate, gaps, message age, and (optionally) command latency.

  ros2 run smorphi_bringup link_check --ros-args -r __ns:=/real                    # passive, Ctrl+C for summary
  ros2 run smorphi_bringup link_check --ros-args -r __ns:=/real -p duration:=60.0
  ros2 run smorphi_bringup link_check --ros-args -r __ns:=/real -p probe:=true     # ROBOT MOVES (small turns)

Passive (robot does not move):
  - odom rate and the gaps between messages (a gap > `gap_warn` s is counted as a dropout and logged)
  - odom age = PC receive time - header.stamp. The firmware syncs its clock with the agent
    (rmw_uros_sync_session), so this is roughly the one-way delay, plus a few ms of sync error.
Probe (`probe:=true`, wheels lifted or floor clear): every `probe_period` s send ONE cmd_vel (turn of
`probe_wz` rad/s, alternating sign) and watch /wheel_vel:
  - command latency = time until the wheel targets become non-zero (includes up to one 50 ms publish period)
  - stop time       = time until they are zero again; should be about the 0.5 s firmware command timeout.
"""
import statistics
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray


def pct(values, q):
    if not values:
        return float('nan')
    s = sorted(values)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


class LinkCheck(Node):

    def __init__(self):
        super().__init__('link_check')
        any_type = ParameterDescriptor(dynamic_typing=True)    # accept 60 as well as 60.0

        def p(name, default):
            v = self.declare_parameter(name, default, any_type).value
            return float(v) if isinstance(default, float) else v

        self.duration = p('duration', 0.0)          # s, 0 = until Ctrl+C
        self.gap_warn = p('gap_warn', 0.2)          # s
        self.report_period = p('report_period', 5.0)
        self.probe = p('probe', False)
        self.probe_period = p('probe_period', 2.0)
        self.probe_wz = p('probe_wz', 0.3)

        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, 'wheel_vel', self.on_wheel, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.t_start = time.monotonic()
        self.last_odom = None
        self.gaps, self.ages, self.dropouts = [], [], []    # all-run stats
        self.win_count, self.win_gaps, self.win_ages = 0, [], []
        self.n_odom = 0
        self.n_wheel = 0
        # probe state
        self.probe_sign = 1.0
        self.probe_t0 = None
        self.probe_on = None
        self.latencies, self.stop_times, self.probe_lost = [], [], 0
        self.finished = False

        self.create_timer(self.report_period, self.window_report)
        if self.probe:
            self.get_logger().warn('probe:=true -> the robot will make small turns. Keep the area clear.')
            self.create_timer(self.probe_period, self.send_probe)
        self.get_logger().info(f'Listening on {self.resolve_topic_name("odom")} and '
                               f'{self.resolve_topic_name("wheel_vel")} ...')

    # ---- passive ----
    def on_odom(self, msg):
        now = time.monotonic()
        self.n_odom += 1
        self.win_count += 1
        if self.last_odom is not None:
            gap = now - self.last_odom
            self.gaps.append(gap)
            self.win_gaps.append(gap)
            if gap > self.gap_warn:
                self.dropouts.append(gap)
                self.get_logger().warn(f'odom gap {gap * 1000:.0f} ms')
        self.last_odom = now
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = time.time() - stamp
        if abs(age) > 10.0:            # not wall-clock stamps (e.g. Gazebo sim time): ignore
            if not self.ages and not getattr(self, 'warned_clock', False):
                self.warned_clock = True
                self.get_logger().warn('odom stamps are not synced wall-clock time: age not measured')
        else:
            self.ages.append(age)
            self.win_ages.append(age)

    def window_report(self):
        if self.finished:
            return
        if self.win_count == 0:
            self.get_logger().warn(f'no odom in the last {self.report_period:.0f} s')
        else:
            self.get_logger().info(
                f'odom {self.win_count / self.report_period:5.1f} Hz | gap max '
                f'{max(self.win_gaps, default=0) * 1000:4.0f} ms | age median '
                f'{statistics.median(self.win_ages) * 1000 if self.win_ages else float("nan"):5.1f} ms, max '
                f'{max(self.win_ages, default=float("nan")) * 1000:5.1f} ms')
        self.win_count, self.win_gaps, self.win_ages = 0, [], []

    # ---- probe ----
    def send_probe(self):
        if self.probe_t0 is not None:          # previous probe never completed
            self.probe_lost += 1
            self.get_logger().warn('probe: no wheel_vel response')
        cmd = Twist()
        cmd.angular.z = self.probe_sign * self.probe_wz
        self.probe_sign = -self.probe_sign
        self.probe_t0 = time.monotonic()
        self.probe_on = None
        self.cmd_pub.publish(cmd)

    def on_wheel(self, msg):
        self.n_wheel += 1
        if self.probe_t0 is None or len(msg.data) < 4:
            return
        now = time.monotonic()
        moving = any(abs(v) > 1e-3 for v in msg.data[:4])
        if self.probe_on is None and moving:
            self.probe_on = now
            self.latencies.append(now - self.probe_t0)
        elif self.probe_on is not None and not moving:
            self.stop_times.append(now - self.probe_t0)
            self.get_logger().info(f'probe: latency {self.latencies[-1] * 1000:.0f} ms, '
                                   f'stopped after {self.stop_times[-1] * 1000:.0f} ms')
            self.probe_t0 = None

    # ---- summary ----
    def summary(self):
        run = time.monotonic() - self.t_start
        lines = [f'SUMMARY over {run:.0f} s: odom {self.n_odom} msgs ({self.n_odom / max(run, 1e-6):.1f} Hz), '
                 f'wheel_vel {self.n_wheel} msgs']
        if self.gaps:
            lines.append(f'  gap median {statistics.median(self.gaps) * 1000:.0f} ms, p99 '
                         f'{pct(self.gaps, 0.99) * 1000:.0f} ms, max {max(self.gaps) * 1000:.0f} ms, '
                         f'dropouts > {self.gap_warn * 1000:.0f} ms: {len(self.dropouts)}'
                         + (f' (longest {max(self.dropouts) * 1000:.0f} ms)' if self.dropouts else ''))
        if self.ages:
            lines.append(f'  odom age median {statistics.median(self.ages) * 1000:.1f} ms, p95 '
                         f'{pct(self.ages, 0.95) * 1000:.1f} ms, max {max(self.ages) * 1000:.1f} ms')
        if self.probe:
            if self.latencies:
                lines.append(f'  cmd latency median {statistics.median(self.latencies) * 1000:.0f} ms, '
                             f'max {max(self.latencies) * 1000:.0f} ms (n={len(self.latencies)})')
            if self.stop_times:
                lines.append(f'  stop after single cmd median {statistics.median(self.stop_times) * 1000:.0f} ms '
                             f'(firmware timeout 500 ms)')
            lines.append(f'  probes without response: {self.probe_lost}')
        print('\n'.join(lines), flush=True)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C -> we still send a stop
    node = LinkCheck()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.duration > 0 and time.monotonic() - node.t_start >= node.duration:
                node.finished = True
    except KeyboardInterrupt:
        pass
    finally:
        if node.probe:
            try:
                node.cmd_pub.publish(Twist())
            except Exception:
                pass
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
