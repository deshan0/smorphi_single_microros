"""Motion behaviours for one robot.

    ros2 launch smorphi_motion motion.launch.py robot_ns:=sim
    ros2 launch smorphi_motion motion.launch.py robot_ns:=real

Then send a goal (RViz "2D Goal Pose", or ros2 topic pub /goal_pose ...) or a shape:
    ros2 run smorphi_motion shape_publisher --ros-args -r __ns:=/sim -p shape:=circle -p size:=0.5
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ns = LaunchConfiguration('robot_ns')
    max_lin = LaunchConfiguration('max_lin')
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='sim', description='real or sim'),
        DeclareLaunchArgument('max_lin', default_value='0.15', description='Speed limit (m/s)'),
        Node(package='smorphi_motion', executable='goto_point', namespace=ns, output='screen',
             parameters=[{'max_lin': max_lin}]),
        Node(package='smorphi_motion', executable='path_follower', namespace=ns, output='screen',
             parameters=[{'cruise': 0.10}]),
    ])
