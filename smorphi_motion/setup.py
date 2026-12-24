from glob import glob
from setuptools import setup

package_name = 'smorphi_motion'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='smorphi_single_microros contributors',
    maintainer_email='maintainer@example.com',
    description='Go-to-point, path following and shape paths for Smorphi Single.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'goto_point = smorphi_motion.goto_point_node:main',
            'path_follower = smorphi_motion.path_follower_node:main',
            'shape_publisher = smorphi_motion.shape_publisher:main',
            'odom_test = smorphi_motion.odom_test:main',
        ],
    },
)
