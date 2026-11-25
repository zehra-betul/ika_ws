"""
Localization of all race robots on one shared map.

One map_server publishes the race map on /map. Every robot gets its own AMCL in its
namespace, which publishes map -> <robot_name>/odom, so all robots live in the same
map frame and their poses can be compared directly.

Run it after race_sim.launch.py:
    ros2 launch ika race_localization.launch.py
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PACKAGE_NAME = 'ika'

# The lifecycle managers start a few seconds after the nodes they manage. Otherwise Fast
# DDS may drop the answer of a lifecycle service call and the bringup hangs for good
# (same reason as in race_navigation.launch.py).
LIFECYCLE_MANAGER_DELAY = 5.0


def delayed(node):
    return TimerAction(period=LIFECYCLE_MANAGER_DELAY, actions=[node])


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory(PACKAGE_NAME)

    with open(LaunchConfiguration('race_config').perform(context)) as f:
        race = yaml.safe_load(f)
    # AMCL starts from the tuned values of the single robot setup
    with open(LaunchConfiguration('params_file').perform(context)) as f:
        amcl_defaults = yaml.safe_load(f)['amcl']['ros__parameters']

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': os.path.join(pkg_share, 'maps', race['map']),
        }],
    )
    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}],
    )
    actions = [map_server, delayed(map_lifecycle)]

    for robot in race['robots']:
        name = robot['name']
        start = robot['start']

        amcl_params = dict(amcl_defaults)
        amcl_params.update({
            'use_sim_time': True,
            'global_frame_id': 'map',
            'odom_frame_id': f'{name}/odom',
            'base_frame_id': f'{name}/base_footprint',
            'scan_topic': 'scan',  # relative: /<robot_name>/scan
            'map_topic': '/map',   # absolute: the shared map
            # The map is in Gazebo world coordinates, so the start pose is the initial pose
            'set_initial_pose': True,
            'initial_pose': {
                'x': float(start['x']),
                'y': float(start['y']),
                'z': 0.0,
                'yaw': float(start['yaw']),
            },
        })

        actions.append(Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            namespace=name,
            output='screen',
            parameters=[amcl_params],
        ))
        # One lifecycle manager per robot: the bond between the manager and the node
        # uses the plain node name, so both must be in the same namespace
        actions.append(delayed(Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            namespace=name,
            output='screen',
            parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['amcl']}],
        )))

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory(PACKAGE_NAME)

    return LaunchDescription([
        DeclareLaunchArgument(
            'race_config',
            default_value=os.path.join(pkg_share, 'config', 'race.yaml'),
            description='Race setup: world, map, robots with start poses, finish'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_params.yaml'),
            description='Nav2 parameters; the amcl section is used for every robot'),
        OpaqueFunction(function=launch_setup),
    ])