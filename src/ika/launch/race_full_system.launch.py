"""
The whole race system with one command: Gazebo with all robots, localization on the
shared map, Nav2 for every robot and RViz.

    ros2 launch ika race_full_system.launch.py
    ros2 launch ika race_full_system.launch.py shuffle_grid:=false   # starts as in race.yaml
    ros2 launch ika race_full_system.launch.py navigation:=false     # sim + localization only

Grid lottery: by default the start poses of the race config are drawn randomly among
the robots at every launch, so no robot always gets the better start. The drawn setup
is written to /tmp/ika_race_config.yaml and used by all parts.

The parts start one after another, like in full_system.launch.py. If Gazebo needs
longer to load on your machine, increase the delays below.
"""

import os
import random
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PACKAGE_NAME = 'ika'

# Seconds after the start. Gazebo loads the world and spawns the robots first, then
# localization, then Nav2. RViz starts last: without a GPU it is the heaviest part and
# slowed down the Nav2 bringup when both started at the same time.
LOCALIZATION_DELAY = 6.0
RVIZ_DELAY = 8.0
NAVIGATION_DELAY = 10.0


def draw_start_grid(race_config):
    """Shuffle the start poses among the robots; return the new config file and a summary."""
    with open(race_config) as f:
        race = yaml.safe_load(f)

    starts = [robot['start'] for robot in race['robots']]
    random.shuffle(starts)
    for robot, start in zip(race['robots'], starts):
        robot['start'] = start

    path = os.path.join(tempfile.gettempdir(), 'ika_race_config.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(race, f, sort_keys=False)
    summary = ', '.join(
        f"{robot['name']} at ({robot['start']['x']}, {robot['start']['y']})"
        for robot in race['robots'])
    return path, summary


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory(PACKAGE_NAME)
    launch_dir = os.path.join(pkg_share, 'launch')

    actions = []
    race_config = LaunchConfiguration('race_config').perform(context)
    if LaunchConfiguration('shuffle_grid').perform(context).lower() == 'true':
        race_config, summary = draw_start_grid(race_config)
        actions.append(LogInfo(msg=f'Start grid lottery: {summary}'))

    def include(file_name, arguments, condition=None):
        # Scoped group: arguments declared inside one included file do not leak into the
        # others (Gazebo declares an empty params_file, which hid the Nav2 params_file)
        return GroupAction(
            [IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, file_name)),
                launch_arguments=arguments.items(),
            )],
            condition=condition,
        )

    sim = include('race_sim.launch.py', {
        'race_config': race_config,
        'world': LaunchConfiguration('world'),
    })

    localization = TimerAction(
        period=LOCALIZATION_DELAY,
        actions=[include(
            'race_localization.launch.py', {'race_config': race_config},
            IfCondition(LaunchConfiguration('localization')))],
    )

    navigation = TimerAction(
        period=NAVIGATION_DELAY,
        actions=[include(
            'race_navigation.launch.py', {'race_config': race_config},
            IfCondition(LaunchConfiguration('navigation')))],
    )

    rviz_config = os.path.join(pkg_share, 'rviz', 'race.rviz')
    rviz = TimerAction(
        period=RVIZ_DELAY,
        actions=[Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
        )],
    )

    return actions + [sim, localization, rviz, navigation]


def generate_launch_description():
    pkg_share = get_package_share_directory(PACKAGE_NAME)

    return LaunchDescription([
        DeclareLaunchArgument(
            'race_config',
            default_value=os.path.join(pkg_share, 'config', 'race.yaml'),
            description='Race setup: world, map, robots with start poses, finish'),
        DeclareLaunchArgument(
            'shuffle_grid', default_value='true',
            description='Draw the start poses randomly among the robots'),
        DeclareLaunchArgument(
            'world', default_value='',
            description='Gazebo world file; empty uses the world of the race config'),
        DeclareLaunchArgument(
            'localization', default_value='true',
            description='Start map_server and one AMCL per robot'),
        DeclareLaunchArgument(
            'navigation', default_value='true',
            description='Start Nav2 for every robot (needs localization)'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start RViz with rviz/race.rviz'),
        OpaqueFunction(function=launch_setup),
    ])