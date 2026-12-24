from glob import glob
from setuptools import setup

package_name = 'smorphi_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='smorphi_single_microros contributors',
    maintainer_email='maintainer@example.com',
    description='Gazebo Fortress simulation of Smorphi Single.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cmd_vel_watchdog = smorphi_gazebo.cmd_vel_watchdog:main',
        ],
    },
)
