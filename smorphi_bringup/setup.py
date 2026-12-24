from glob import glob
from setuptools import setup

package_name = 'smorphi_bringup'

setup(
    name=package_name,
    version='0.1.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='smorphi_single_microros contributors',
    maintainer_email='maintainer@example.com',
    description='Real-robot bringup for Smorphi Single over micro-ROS.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odom_tf_broadcaster = smorphi_bringup.odom_tf_broadcaster:main',
            'fleet_status = smorphi_bringup.fleet_status:main',
            'link_check = smorphi_bringup.link_check:main',
        ],
    },
)
