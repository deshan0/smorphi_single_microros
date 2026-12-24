"""Real Smorphi Single over micro-ROS (Wi-Fi).

    ros2 launch smorphi_bringup real.launch.py
    ros2 launch smorphi_bringup real.launch.py agent:=false rviz:=false
    ros2 launch smorphi_bringup real.launch.py namespace:=smorphi1      # robot with its own name

Several robots at once: fleet.launch.py.

Starts: micro-ROS agent (UDP), odom -> base_link TF, robot_state_publisher (model), RViz.
The agent comes from the micro_ros_agent package: source its workspace first
(e.g. ~/microros_ws/install/local_setup.bash), or run agent:=false with the Docker agent.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ns = LaunchConfiguration('namespace')
    agent = LaunchConfiguration('agent')
    port = LaunchConfiguration('agent_port')
    rviz = LaunchConfiguration('rviz')

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('smorphi_description'), 'urdf', 'smorphi.urdf.xacro'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' prefix:=', ns, '/']), value_type=str)
    rviz_config = PathJoinSubstitution([FindPackageShare('smorphi_bringup'), 'rviz', 'real.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='real',
                              description='Robot namespace; must match the name stored on the robot'),
        DeclareLaunchArgument('agent', default_value='true', description='Start the micro-ROS agent'),
        DeclareLaunchArgument('agent_port', default_value='8888', description='Agent UDP port (AGENT_PORT in secrets.h)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),

        Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
             arguments=['udp4', '--port', port], output='screen', condition=IfCondition(agent)),

        Node(package='smorphi_bringup', executable='odom_tf_broadcaster', namespace=ns,
             parameters=[{'odom_topic': 'odom'}], output='screen'),

        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
             parameters=[{'robot_description': robot_description}], output='screen'),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config, '-f', [ns, '/odom']],
             remappings=[(f'/real/{t}', ['/', ns, f'/{t}'])
                         for t in ('robot_description', 'odom', 'path', 'goal_pose')],
             condition=IfCondition(rviz), output='log'),
    ])
