#!/usr/bin/env python3
#
# Based on turtlebot3_gazebo/launch/multi_robot.launch.py (ROBOTIS, Apache-2.0).
# Authors of the original: Joep Tool, HyunGyu Kim
#
# Spawns two TurtleBot3 Waffles (namespaces waffle1 / waffle2) in the House + human world.
# Each robot's SDF is patched on the fly:
#   * odom / base / scan frames get the robot prefix (waffle1/odom, waffle1/base_footprint, ...)
#   * the RGB camera becomes an RGB-D camera (640x480 @ 10 Hz) so the victim detector gets real depth:
#       <ns>/camera/image_raw, <ns>/camera/depth/image_raw, <ns>/camera/camera_info
import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace

NAMESPACES = ['waffle1', 'waffle2']
POSES = [[1.3, 3.2], [-4.0, 1.8]]          # must match ROBOTS in multi_robot_bt.launch.py


def patch_sdf(src, ns):
    tree = ET.parse(src)
    root = tree.getroot()
    for tag in root.iter('odometry_frame'):
        tag.text = f'{ns}/odom'
    # base_footprint (NOT base_link): robot_state_publisher already publishes base_footprint -> base_link,
    # so using base_link here would give base_link two parents in TF.
    for tag in root.iter('robot_base_frame'):
        tag.text = f'{ns}/base_footprint'
    for tag in root.iter('frame_name'):
        tag.text = f'{ns}/base_scan'

    # camera -> RGB-D camera (gazebo_ros_camera publishes image_raw + depth/image_raw for type="depth")
    for sensor in root.iter('sensor'):
        if sensor.get('name') != 'camera':
            continue
        sensor.set('type', 'depth')
        sensor.find('update_rate').text = '10'
        sensor.find('visualize').text = 'false'
        cam = sensor.find('camera')
        cam.find('image/width').text = '640'
        cam.find('image/height').text = '480'
        cam.find('clip/near').text = '0.05'
        cam.find('clip/far').text = '10.0'
        plugin = sensor.find('plugin')
        for name, value in (('frame_name', f'{ns}/camera_rgb_optical_frame'),
                            ('min_depth', '0.1'), ('max_depth', '10.0')):
            el = plugin.find(name)
            if el is None:
                el = ET.SubElement(plugin, name)
            el.text = value

    out = tempfile.NamedTemporaryFile(mode='w', suffix=f'_{ns}.sdf', delete=False)
    out.write('<?xml version="1.0" ?>\n' + ET.tostring(root, encoding='unicode'))
    out.close()
    return out.name


def generate_launch_description():
    tb3_launch = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    gazebo_ros = get_package_share_directory('gazebo_ros')
    model_sdf = os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                             'models', 'turtlebot3_waffle', 'model.sdf')
    default_world = os.path.join(get_package_share_directory('team2'),
                                 'worlds', 'turtlebot3_house_with_human.world')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    ld = LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Gazebo world (default: House + human victim)'),
        DeclareLaunchArgument('gui', default_value='true', description='start the Gazebo client window'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(gui)),
    ])

    for ns, (x, y) in zip(NAMESPACES, POSES):
        sdf = patch_sdf(model_sdf, ns)
        ld.add_action(GroupAction([
            PushRosNamespace(ns),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
                launch_arguments={'use_sim_time': use_sim_time, 'frame_prefix': ns}.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'multi_spawn_turtlebot3.launch.py')),
                launch_arguments={'x_pose': str(x), 'y_pose': str(y), 'robot_name': ns,
                                  'namespace': ns, 'sdf_path': sdf}.items()),
        ]))
    return ld
