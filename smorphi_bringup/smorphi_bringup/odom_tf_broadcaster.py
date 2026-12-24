"""Publish the TF odom -> base_link from a nav_msgs/Odometry topic.

The ESP32 publishes /<ns>/odom but no TF (keeps the firmware small). Frame names are
taken from the message itself (header.frame_id -> child_frame_id), e.g. real/odom -> real/base_link.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):

    def __init__(self):
        super().__init__('odom_tf_broadcaster')
        topic = self.declare_parameter('odom_topic', 'odom').value
        # stamp_now: stamp TF with this node's clock instead of the message time. Used when a Gazebo
        # (sim-time) robot is shown together with the real (wall-time) robot in one RViz.
        self.stamp_now = self.declare_parameter('stamp_now', False).value
        self.broadcaster = TransformBroadcaster(self)
        # Best effort subscriber: accepts both reliable and best-effort publishers.
        self.create_subscription(Odometry, topic, self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f'Broadcasting TF from {self.resolve_topic_name(topic)}')

    def on_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header = msg.header
        if self.stamp_now:
            t.header.stamp = self.get_clock().now().to_msg()
        t.child_frame_id = msg.child_frame_id
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
