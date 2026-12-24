"""Simulated Smorphi Single in Gazebo Fortress, same ROS interface as the real robot.

    ros2 launch smorphi_gazebo sim.launch.py
    ros2 launch smorphi_gazebo sim.launch.py gui:=false rviz:=false

Topics: /<ns>/cmd_vel (in), /<ns>/odom (out), TF <ns>/odom -> <ns>/base_link.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ns = LaunchConfiguration('namespace')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
    # Without sim time (twin mode) the TF is restamped with wall time so it matches the real robot.
    stamp_now = ParameterValue(PythonExpression(["'", use_sim_time, "' != 'true'"]), value_type=bool)

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('smorphi_description'), 'urdf', 'smorphi.urdf.xacro'])
    robot_description = ParameterValue(Command(
        ['xacro ', xacro_file, ' prefix:=', ns, '/', ' sim:=true', ' namespace:=', ns]), value_type=str)

    # -r: start running; -s: server only (no Gazebo window)
    gz_args = PythonExpression(["'-r ' + ('' if '", gui, "' == 'true' else '-s ') + '", world, "'"])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='sim'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='false when shown together with the real robot (twin mode)'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [FindPackageShare('smorphi_gazebo'), 'worlds', 'empty.sdf'])),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': gz_args}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
             parameters=[{'robot_description': robot_description}, sim_time], output='screen'),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', PythonExpression(["'/", ns, "/robot_description'"]),
                        '-name', PythonExpression(["'smorphi_", ns, "'"]), '-z', '0.001']),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             arguments=[
                 '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                 PythonExpression(["'/", ns, "/cmd_vel_gz@geometry_msgs/msg/Twist]ignition.msgs.Twist'"]),
                 PythonExpression(["'/", ns, "/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry'"]),
             ],
             parameters=[sim_time]),

        Node(package='smorphi_gazebo', executable='cmd_vel_watchdog', namespace=ns,
             parameters=[sim_time], output='screen'),

        Node(package='smorphi_bringup', executable='odom_tf_broadcaster', namespace=ns,
             parameters=[{'odom_topic': 'odom', 'stamp_now': stamp_now}, sim_time], output='screen'),

        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution([FindPackageShare('smorphi_gazebo'), 'rviz', 'sim.rviz'])],
             parameters=[sim_time]),
    ])
