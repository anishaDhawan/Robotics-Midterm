from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'team2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include all launch files
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        # Include all config files (nav2 / slam params, rviz)
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml')) + glob(os.path.join('config', '*.rviz'))),
        # House + human world, and the YOLOv8n weights used by victim_detector
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*.world'))),
        (os.path.join('share', package_name, 'models'), glob(os.path.join('models', '*.pt'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team2',
    maintainer_email='team2@todo.todo',
    description='Team 2: midterm + final project (2-robot victim search with py_trees_ros)',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'navigation = team2.navigation:main',
            'human_location = team2.human_location:main',
            'explore = team2.explore_node:main', # Maps 'explore' to explore_node.py,
            'bt_robot = team2.bt_robot:main',
            'render_bt = team2.bt_robot:render_main',
            'victim_detector = team2.victim_detector:main',
            'map_merger = team2.map_merger:main',
            'mission_monitor = team2.mission_monitor:main',
        ],
    },
)
