import os
from glob import glob
from setuptools import setup

package_name = 'robot_sim_v6'

setup(
    name=package_name,
    version='0.4.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'route_follower = robot_sim_v6.route_follower:main',
        'arena_markers = robot_sim_v6.arena_markers:main',
        'gen_world = robot_sim_v6.gen_world:main',
        'detector = robot_sim_v6.detector_node:main',
        'planner = robot_sim_v6.planner_node:main',
        'monitor = robot_sim_v6.monitor:main',
        'encoder = robot_sim_v6.encoder_node:main',
        'hsv_probe = robot_sim_v6.hsv_probe:main',
    ]},
)
