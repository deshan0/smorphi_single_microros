"""Several real Smorphi robots, one PC and one micro-ROS agent.

    ros2 launch smorphi_bringup fleet.launch.py                                 # robots from config/fleet.yaml
    ros2 launch smorphi_bringup fleet.launch.py config:=/path/to/my_fleet.yaml
    ros2 launch smorphi_bringup fleet.launch.py robots:=smorphi1,smorphi3       # only these
    ros2 launch smorphi_bringup fleet.launch.py world_tf:=false                 # a camera etc. gives the positions

Per robot: /<name>/cmd_vel, odom, wheel_vel, stop, goal_pose, path and TF world -> <name>/odom -> <name>/base_link.
For all:   /stop_all (std_msgs/Bool) and /fleet/status (diagnostic_msgs/DiagnosticArray, who is online and where).
"""
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

COLOURS = ['255; 25; 0', '25; 150; 255', '60; 200; 80', '255; 170; 0', '200; 80; 255', '0; 200; 200']


def rviz_config(names):
    """Build a fleet view from the single-robot one: model, odometry and path of every robot."""
    with open(os.path.join(get_package_share_directory('smorphi_bringup'), 'rviz', 'real.rviz')) as f:
        text = f.read()
    config = yaml.safe_load(text)
    manager = config['Visualization Manager']
    shared = [d for d in manager['Displays'] if '/real/' not in str(d)]
    displays = list(shared)
    for i, name in enumerate(names):
        one = yaml.safe_load(text.replace('/real/', f'/{name}/').replace('(real)', f'({name})'))
        for d in one['Visualization Manager']['Displays']:
            if f'/{name}/' in str(d):
                if 'Shape' in d:
                    d['Shape']['Color'] = COLOURS[i % len(COLOURS)]
                displays.append(d)
    manager['Displays'] = displays
    manager['Global Options']['Fixed Frame'] = 'world'
    for tool in manager['Tools']:
        if tool['Class'].endswith('SetGoal'):
            tool['Topic']['Value'] = f'/{names[0]}/goal_pose'
    config['Panels'].append({'Class': 'rviz_common/Tool Properties', 'Name': 'Tool Properties'})
    out = tempfile.NamedTemporaryFile('w', prefix='smorphi_fleet_', suffix='.rviz', delete=False)
    with out:
        yaml.safe_dump(config, out, sort_keys=False)
    return out.name


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    with open(os.path.expanduser(arg('config'))) as f:
        poses = yaml.safe_load(f)['robots']
    names = [n.strip() for n in arg('robots').split(',') if n.strip()] or list(poses)
    share = get_package_share_directory('smorphi_bringup')
    motion_share = get_package_share_directory('smorphi_motion')

    def include(directory, file, args):   # scoped: arguments of one robot must not leak into the next
        return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(directory, 'launch', file)), launch_arguments=args.items())])

    actions = [Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent', output='screen',
                    arguments=['udp4', '--port', arg('agent_port')], condition=IfCondition(arg('agent')))]
    for name in names:
        pose = poses.get(name) or {}
        actions.append(include(share, 'real.launch.py', {'namespace': name, 'agent': 'false', 'rviz': 'false'}))
        if arg('world_tf').lower() == 'true' and not pose.get('external'):   # else an external node publishes it
            actions.append(Node(
                package='tf2_ros', executable='static_transform_publisher', name=f'world_to_{name}',
                arguments=['--x', str(pose.get('x', 0.0)), '--y', str(pose.get('y', 0.0)),
                           '--yaw', str(math.radians(pose.get('yaw', 0.0))),
                           '--frame-id', 'world', '--child-frame-id', f'{name}/odom']))
        if arg('motion') == 'true':
            actions.append(include(motion_share, 'motion.launch.py', {'robot_ns': name}))
    actions.append(Node(package='smorphi_bringup', executable='fleet_status', output='screen',
                        parameters=[{'robots': names}]))
    if arg('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='log', arguments=['-d', rviz_config(names)]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(
            get_package_share_directory('smorphi_bringup'), 'config', 'fleet.yaml'),
            description='Robot names and start poses'),
        DeclareLaunchArgument('robots', default_value='', description='Comma-separated names; empty = all in config'),
        DeclareLaunchArgument('world_tf', default_value='true',
                              description='Publish world -> <robot>/odom from the start poses; false = external source'),
        DeclareLaunchArgument('motion', default_value='true', description='Start goto_point and path_follower per robot'),
        DeclareLaunchArgument('agent', default_value='true', description='Start the micro-ROS agent'),
        DeclareLaunchArgument('agent_port', default_value='8888', description='Agent UDP port, the same for all robots'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        OpaqueFunction(function=setup),
    ])
