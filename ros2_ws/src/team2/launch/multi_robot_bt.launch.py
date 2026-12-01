import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction, TimerAction, SetEnvironmentVariable, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace, SetRemap, SetParameter

ROBOTS = {
    'waffle1': {'spawn': (1.3, 3.2), 'other': 'waffle2', 'tag': 'w1'},   # spawn must match two_waffles.launch.py
    'waffle2': {'spawn': (-4.0, 1.8), 'other': 'waffle1', 'tag': 'w2'},
}


def generate_launch_description():
    team2 = get_package_share_directory('team2')
    launch_dir, cfg = os.path.join(team2, 'launch'), os.path.join(team2, 'config')
    slam_launch = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_sync_launch.py')

    ld = LaunchDescription([
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity}] [{name}]: {message}'),
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(launch_dir, 'two_waffles.launch.py'))),
        # TB3 Gazebo odometry is in WORLD coordinates (odom == world), so each SLAM map frame is already
        # aligned with the world frame: no spawn offset needed anywhere.
        Node(package='team2', executable='map_merger', name='map_merger', output='screen',
             parameters=[{'waffle1_spawn': [0.0, 0.0], 'waffle2_spawn': [0.0, 0.0]}]),
    ])

    ld.add_action(DeclareLaunchArgument('rviz', default_value='false'))
    ld.add_action(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                       arguments=['-d', os.path.join(cfg, 'multi_robot.rviz')],
                       parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))))

    ld.add_action(DeclareLaunchArgument('auto_shutdown', default_value='false'))
    # optional: -> victim_truth:='[x, y]' (Gazebo pose of the human) to score the real 2 m criterion
    ld.add_action(DeclareLaunchArgument('victim_truth', default_value='[0.0]'))
    monitor = Node(package='team2', executable='mission_monitor', name='mission_monitor', output='screen',
                   parameters=[{'shutdown_on_finish': LaunchConfiguration('auto_shutdown'),
                                'victim_truth': LaunchConfiguration('victim_truth')}])
    ld.add_action(TimerAction(period=24.0, actions=[monitor]))      # same time as the BT nodes start
    ld.add_action(RegisterEventHandler(
        OnProcessExit(target_action=monitor, on_exit=[EmitEvent(event=Shutdown(reason='mission finished'))]),
        condition=IfCondition(LaunchConfiguration('auto_shutdown'))))

    for ns, r in ROBOTS.items():
        x, y = 0.0, 0.0   # identity: waffleN/map == map == Gazebo world (see note above)
        ld.add_action(Node(package='tf2_ros', executable='static_transform_publisher',
                           arguments=['--x', str(x), '--y', str(y), '--z', '0', '--yaw', '0', '--pitch', '0',
                                      '--roll', '0', '--frame-id', 'map', '--child-frame-id', f'{ns}/map']))

        slam = GroupAction([
            PushRosNamespace(ns),
            SetRemap(src='tf', dst='/tf'), SetRemap(src='tf_static', dst='/tf_static'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(slam_launch), launch_arguments={
                'use_sim_time': 'True',
                'slam_params_file': os.path.join(cfg, f"{r['tag']}_slam.yaml")}.items()),
        ])
        nav2 = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation_launch.py')),
            launch_arguments={'namespace': ns,
                              'params_file': os.path.join(cfg, f"nav2_params_{r['tag']}.yaml")}.items())
        brains = GroupAction([
            PushRosNamespace(ns),
            SetRemap(src='tf', dst='/tf'), SetRemap(src='tf_static', dst='/tf_static'),
            Node(package='team2', executable='victim_detector', name='victim_detector', output='screen'),
            Node(package='team2', executable='bt_robot', name='bt_node', output='screen',
                 parameters=[{'other_ns': r['other']}]),
        ])
        # staggered start: sim/spawn -> SLAM -> Nav2 -> BT + detector
        ld.add_action(TimerAction(period=10.0, actions=[slam]))
        ld.add_action(TimerAction(period=14.0, actions=[nav2]))
        ld.add_action(TimerAction(period=24.0, actions=[brains]))
    return ld