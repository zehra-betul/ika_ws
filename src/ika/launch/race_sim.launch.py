"""
Race simulation: one Gazebo world with several identical ika robots.

The track (world, start poses, finish) comes from a race config file, config/race.yaml
by default. Every robot listed there is started by spawn_robot.launch.py in its own
namespace.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


PACKAGE_NAME = 'ika'


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory(PACKAGE_NAME)

    with open(LaunchConfiguration('race_config').perform(context)) as f:
        race = yaml.safe_load(f)

    # A world given on the command line overrides the world of the race config
    world = LaunchConfiguration('world').perform(context)
    if not world:
        world = os.path.join(pkg_share, 'worlds', race['world'])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world, 'use_sim_time': 'true'}.items(),
    )

    spawn_launch = os.path.join(pkg_share, 'launch', 'spawn_robot.launch.py')
    robots = []
    for robot in race['robots']:
        start = robot['start']
        # Scoped group: the arguments of one robot do not leak into the next one
        robots.append(GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(spawn_launch),
                launch_arguments={
                    'robot_name': robot['name'],
                    'x': str(start['x']),
                    'y': str(start['y']),
                    'yaw': str(start['yaw']),
                    'chassis_color': robot['color'],
                    'use_sim_time': 'true',
                }.items(),
            ),
        ]))

    return [gazebo, *robots]


def generate_launch_description():
    pkg_share = get_package_share_directory(PACKAGE_NAME)

    return LaunchDescription([
        DeclareLaunchArgument(
            'race_config',
            default_value=os.path.join(pkg_share, 'config', 'race.yaml'),
            description='Race setup: world, robots with start poses, finish'),
        DeclareLaunchArgument(
            'world', default_value='',
            description='Gazebo world file; empty uses the world of the race config'),
        OpaqueFunction(function=launch_setup),
    ])