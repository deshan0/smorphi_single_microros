"""Digital twin: real Smorphi + Gazebo Smorphi that follows it, both in one RViz.

    ros2 launch smorphi_twin twin.launch.py
    ros2 launch smorphi_twin twin.launch.py gui:=false sim_offset_y:=0.0

Drive the real robot on /real/cmd_vel (e.g. teleop). Do not command /sim/cmd_vel yourself.
In RViz the sim robot is drawn sim_offset_y metres to the left so both are visible.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    agent = LaunchConfiguration('agent')
    offset = LaunchConfiguration('sim_offset_y')

    def include(pkg, file, args):
        # Scoped group: launch arguments of included files are otherwise shared, and the real robot's
        # namespace:=real would leak into the sim include (sim nodes ending up under /real).
        return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), 'launch', file])),
            launch_arguments=args.items())])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('agent', default_value='true', description='Start the micro-ROS agent'),
        DeclareLaunchArgument('sim_offset_y', default_value='0.5',
                              description='RViz only: draw the sim robot this far to the left (m)'),

        include('smorphi_bringup', 'real.launch.py', {'namespace': 'real', 'rviz': 'false', 'agent': agent}),
        include('smorphi_gazebo', 'sim.launch.py', {'namespace': 'sim', 'rviz': 'false', 'gui': gui, 'use_sim_time': 'false'}),

        # Common root frame for RViz: world -> real/odom, world -> sim/odom (offset for visibility).
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_real_odom',
             arguments=['--frame-id', 'world', '--child-frame-id', 'real/odom']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_sim_odom',
             arguments=['--y', offset, '--frame-id', 'world', '--child-frame-id', 'sim/odom']),

        Node(package='smorphi_twin', executable='twin_node', output='screen'),

        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution([FindPackageShare('smorphi_twin'), 'rviz', 'twin.rviz'])]),
    ])
