import os
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace, SetRemap
from launch.substitutions import LaunchConfiguration


MAX_LIN = 0.35   # m/s  <- edit this to change top linear speed (waffle default 0.22-0.26)
MAX_ANG = 1.5    # rad/s


def _patch_params(params, namespace):
    ROBOT_RADIUS = 0.17
    INFLATION = 0.35
    SCALING = 4.0

    odom_frame = f'{namespace}/odom'
    base_frame = f'{namespace}/base_link'
    # CHANGED vs midterm: every robot plans on the MERGED map (/map) in the shared 'map' frame, so it can
    # plan through areas the OTHER robot explored (frontier goals come from the merged map). The TF chain
    # map -> <ns>/map -> <ns>/odom -> <ns>/base_link comes from the static TF + that robot's slam_toolbox.
    map_frame = 'map'
    map_topic = '/map'

    g = params['global_costmap']['global_costmap']['ros__parameters']
    g.update(
        rolling_window=False, width=24, height=24, origin_x=-12.0, origin_y=-12.0,
        resolution=0.05, track_unknown_space=True, robot_radius=ROBOT_RADIUS,
        global_frame=map_frame, robot_base_frame=base_frame,
        plugins=['static_layer', 'obstacle_layer', 'inflation_layer'],
    )
    g.setdefault('static_layer', {}).update({'map_subscribe_transient_local': True, 'map_topic': map_topic})
    g.setdefault('inflation_layer', {}).update(inflation_radius=INFLATION, cost_scaling_factor=SCALING)
    g.setdefault('obstacle_layer', {}).update({'observation_sources': 'scan'})
    g['obstacle_layer'].setdefault('scan', {}).update(
        {'topic': f'/{namespace}/scan', 'data_type': 'LaserScan', 'clearing': True, 'marking': True})

    l = params['local_costmap']['local_costmap']['ros__parameters']
    l.update(robot_radius=ROBOT_RADIUS, global_frame=odom_frame, robot_base_frame=base_frame)
    l.setdefault('inflation_layer', {}).update(inflation_radius=INFLATION, cost_scaling_factor=SCALING)
    for layer in ('voxel_layer', 'obstacle_layer'):
        if layer in l:
            l[layer].update({'observation_sources': 'scan'})
            l[layer].setdefault('scan', {}).update(
                {'topic': f'/{namespace}/scan', 'data_type': 'LaserScan', 'clearing': True, 'marking': True})

    if 'bt_navigator' in params:
        bt = params['bt_navigator']['ros__parameters']
        bt.update(global_frame=map_frame, robot_base_frame=base_frame, odom_topic=f'/{namespace}/odom')

    # the recovery behaviors (spin/backup/wait) default to frames 'odom'/'base_link' -> must be namespaced
    bs = params.setdefault('behavior_server', {}).setdefault('ros__parameters', {})
    bs.update(global_frame=odom_frame, robot_base_frame=base_frame, use_sim_time=True)

    if 'planner_server' in params:
        planner = params['planner_server']['ros__parameters']
        planner['GridBased'].update(allow_unknown=True, use_astar=True)
        planner['expected_planner_frequency'] = 2.0

    if 'controller_server' in params:
        controller = params['controller_server']['ros__parameters']
        controller['controller_frequency'] = 5.0          # raise to 10 if your CPU keeps up
        # speed matters for the 5-min objective (Gazebo has no hard 0.26 m/s cap, the limits are in these params)
        controller['FollowPath'].update(
            max_vel_x=MAX_LIN, max_speed_xy=MAX_LIN, max_vel_theta=MAX_ANG,
            acc_lim_x=2.5, decel_lim_x=-2.5, sim_time=1.7)

    # Nav2 velocity_smoother clips cmd_vel after the controller; its defaults can cap you below MAX_LIN
    vs = params.setdefault('velocity_smoother', {}).setdefault('ros__parameters', {})
    vs.update(max_velocity=[MAX_LIN, 0.0, MAX_ANG], min_velocity=[-MAX_LIN, 0.0, -MAX_ANG],
              max_accel=[2.5, 0.0, 3.2], max_decel=[-2.5, 0.0, -3.2], use_sim_time=True)

    return params


def _launch_setup(context):
    nav2_dir = get_package_share_directory('nav2_bringup')
    namespace = LaunchConfiguration('namespace').perform(context)
    if not namespace:
        raise RuntimeError('robot namespace must be provided')
    params_file = LaunchConfiguration('params_file').perform(context)
    with open(params_file, 'r') as f:
        params = yaml.safe_load(f)
    params = _patch_params(params, namespace)

    patched_file = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    yaml.dump(params, patched_file)
    patched_file.close()

    return [
        GroupAction([
            PushRosNamespace(namespace),
            SetRemap(src='tf', dst='/tf'),
            SetRemap(src='tf_static', dst='/tf_static'),
            SetRemap(src='/tf', dst='/tf'),
            SetRemap(src='/tf_static', dst='/tf_static'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': 'True',
                    'params_file': patched_file.name,
                    'autostart': 'True',
                    'use_composition': 'False'
                }.items())
        ])
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='waffle1'),
        DeclareLaunchArgument('params_file', description='Path to robot-specific nav2 params'),
        OpaqueFunction(function=_launch_setup)
    ])
