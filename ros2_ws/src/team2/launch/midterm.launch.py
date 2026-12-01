import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter, PushRosNamespace, SetRemap
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    team2_dir = get_package_share_directory('team2')
    nav_launch_path = os.path.join(team2_dir, 'launch', 'navigation_launch.py')
    config_dir = os.path.join(team2_dir, 'config')

    robots = [
        {
            'namespace': 'waffle1',
            'params': os.path.join(
                config_dir,
                'nav2_params_w1.yaml'
            ),
            'slam_params': os.path.join(config_dir, 'w1_slam.yaml')
        }
        # {
        #     'namespace': 'waffle2',
        #     'params': os.path.join(
        #         config_dir,
        #         'nav2_params_w2.yaml'
        #     ),
        #     'slam_params': os.path.join(config_dir, 'w2_slam.yaml')
        # }
    ]

    launch_actions = [
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT', '[{severity} {time}] [{name}]: {message}')
    ]

    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    slam_launch_path = os.path.join(
        slam_toolbox_dir,
        'launch',
        'online_sync_launch.py'
    )

    slam = GroupAction([
        PushRosNamespace('waffle1'),

        SetRemap(src='tf', dst='/tf'),
        SetRemap(src='tf_static', dst='/tf_static'),

        SetRemap(src='map', dst='/map'),
        SetRemap(src='map_metadata', dst='/map_metadata'),
            
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_path),
            launch_arguments={
                'use_sim_time': 'True',
                'slam_params_file': os.path.join(config_dir, 'w1_slam.yaml')
            }.items()
        )
    ])

    for robot in robots:
        
        namespace = robot['namespace']

        nav2 = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_launch_path),

            launch_arguments={
                'namespace': namespace,
                'params_file': robot['params']
            }.items()
        )
        

        robot_group = GroupAction([
            PushRosNamespace(namespace),

            SetParameter(name='use_sim_time', value=True),
            SetRemap(src='tf', dst='/tf'),
            SetRemap(src='tf_static', dst='/tf_static'),

            Node(
                package='team2',
                executable='navigation',
                name='navigation_node',
                output='screen'
            ),

            Node(
                package='team2',
                executable='human_location',
                name='human_location_node',
                output='screen'
            ),
            
            Node(
                package='team2',
                executable='explore',
                name='explore_node',
                output='screen'
            )             
        ])

        launch_actions.append(nav2)
        launch_actions.append(slam)
        launch_actions.append(robot_group)

    return LaunchDescription(launch_actions)