"""
Nav2 for every race robot, each in its own namespace.

The parameters of the single robot setup (config/nav2_params.yaml) are reused. For every
robot a copy is written with the robot's TF frames (odom -> ika1/odom, ...) and its
topics (/scan -> /ika1/scan, ...); the shared map stays /map. TF is not remapped, so
all robots stay in one TF tree.

Velocity chain of every robot (all topics inside /<robot_name>):
    controller / behaviors -> cmd_vel_nav -> velocity_smoother -> cmd_vel_raw
    -> proximity_guard -> cmd_vel_guarded -> collision_monitor -> cmd_vel (Gazebo)

The other robots are added to the lidar scan by opponent_scan_node.py; the local costmap,
the collision monitor and the proximity guard use that scan (scan_with_opponents).

Run it after race_sim.launch.py and race_localization.launch.py:
    ros2 launch ika race_navigation.launch.py
"""

import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PACKAGE_NAME = 'ika'

LIFECYCLE_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'bt_navigator',
    'waypoint_follower',
    'velocity_smoother',
    'collision_monitor',
]

# Frames that belong to one robot and get the "<robot_name>/" prefix
ROBOT_FRAMES = {'odom', 'base_link', 'base_footprint'}
# Absolute topics shared by all robots; every other absolute topic gets "/<robot_name>"
SHARED_TOPICS = {'/map'}

# Starting the robots one after another keeps the CPU load of the startup lower
ROBOT_START_INTERVAL = 5.0


def namespace_params(tree, robot_name):
    """Copy of a Nav2 parameter tree with the frames and topics of one robot."""
    if isinstance(tree, list):
        return [namespace_params(item, robot_name) for item in tree]
    if not isinstance(tree, dict):
        return tree

    result = {}
    for key, value in tree.items():
        if isinstance(value, str):
            is_frame = key.endswith('frame') or key.endswith('frame_id')
            is_topic = 'topic' in key
            if is_frame and value in ROBOT_FRAMES:
                value = f'{robot_name}/{value}'
            elif is_topic and value.startswith('/') and value not in SHARED_TOPICS:
                value = f'/{robot_name}{value}'
        result[key] = namespace_params(value, robot_name)
    return result


def apply_race_speed(params, max_speed):
    """Raise the top speed of the tuned single robot parameters for the race."""
    follow_path = params['controller_server']['ros__parameters']['FollowPath']
    follow_path['max_vel_x'] = max_speed
    follow_path['max_speed_xy'] = max_speed
    params['velocity_smoother']['ros__parameters']['max_velocity'][0] = max_speed

    # DWB drops trajectories that leave the local costmap, so the costmap must reach
    # sim_time * max_speed plus the padded front of the robot in every direction
    local = params['local_costmap']['local_costmap']['ros__parameters']
    reach = follow_path['sim_time'] * max_speed + 0.93 + local['footprint_padding']
    size = max(local['width'], math.ceil(2.0 * (reach + 0.25)))
    local['width'] = size
    local['height'] = size


def write_robot_bt(robot_name):
    """Default NavigateThroughPoses behavior tree with the base frame of one robot.

    RemovePassedGoals looks up the frame "base_link" unless the tree names another one.
    That frame does not exist here, so every plan of the namespaced robots would fail.
    """
    source = os.path.join(
        get_package_share_directory('nav2_bt_navigator'), 'behavior_trees',
        'navigate_through_poses_w_replanning_and_recovery.xml')
    with open(source) as f:
        tree = f.read()
    tree = tree.replace(
        '<RemovePassedGoals ',
        f'<RemovePassedGoals robot_base_frame="{robot_name}/base_link" ')
    path = os.path.join(tempfile.gettempdir(), f'ika_race_{robot_name}_through_poses.xml')
    with open(path, 'w') as f:
        f.write(tree)
    return path


def write_robot_params(nav2_params, robot_name, max_speed=None):
    """Write the Nav2 parameter file of one robot and return its path."""
    params = namespace_params(nav2_params, robot_name)
    if max_speed:
        apply_race_speed(params, float(max_speed))

    # Parameters missing from nav2_params.yaml whose defaults would be wrong in a namespace:
    # the global costmap would read /<robot_name>/map, the smoother would use base_link
    params['global_costmap']['global_costmap']['ros__parameters']['map_topic'] = '/map'
    smoother = params.setdefault('smoother_server', {}).setdefault('ros__parameters', {})
    smoother['robot_base_frame'] = f'{robot_name}/base_link'

    params['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'] = (
        write_robot_bt(robot_name))

    # Opponents (see opponent_scan_node.py): the local costmap and the collision monitor
    # use the scan with the other robots added. The global costmap keeps the raw scan, so
    # the planned line does not try to go around the other robot (no overtaking yet).
    with_opponents = f'/{robot_name}/scan_with_opponents'
    local = params['local_costmap']['local_costmap']['ros__parameters']
    local['voxel_layer']['scan']['topic'] = with_opponents
    params['collision_monitor']['ros__parameters']['scan']['topic'] = with_opponents

    # Beams that hit nothing return inf, and by default the costmaps ignore them. Then
    # nothing clears the cells where the other robot was: it stays there as a ghost
    # obstacle and blocks the follower for good. With inf_is_valid those beams clear.
    local['voxel_layer']['scan']['inf_is_valid'] = True
    global_costmap = params['global_costmap']['global_costmap']['ros__parameters']
    global_costmap['obstacle_layer']['scan']['inf_is_valid'] = True

    file_content = {
        # Nesting under the namespace makes the keys match /<robot_name>/<node>
        robot_name: params,
        # Also covers helper nodes such as bt_navigator_*_rclcpp_node
        '/**': {'ros__parameters': {'use_sim_time': True}},
    }
    path = os.path.join(tempfile.gettempdir(), f'ika_race_{robot_name}_nav2_params.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(file_content, f, sort_keys=False)
    return path


def robot_nodes(robot_name, params_file, race_robots):
    def nav2_node(package, executable, remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=executable,
            namespace=robot_name,
            output='screen',
            parameters=[params_file],
            remappings=list(remappings),
        )

    return [
        nav2_node('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_smoother', 'smoother_server'),
        nav2_node('nav2_planner', 'planner_server'),
        # Recovery behaviors (spin/backup) also go through the smoother and the guards
        nav2_node('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_bt_navigator', 'bt_navigator'),
        nav2_node('nav2_waypoint_follower', 'waypoint_follower'),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother',
                  [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_raw')]),
        # Adds the other robots to the lidar scan (scan -> scan_with_opponents)
        Node(
            package=PACKAGE_NAME,
            executable='opponent_scan_node.py',
            name='opponent_scan',
            namespace=robot_name,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_name': robot_name,
                'race_robots': race_robots,
            }],
        ),
        # Stops / backs up when an obstacle or another robot is too close
        # (cmd_vel_raw -> cmd_vel_guarded)
        Node(
            package=PACKAGE_NAME,
            executable='proximity_guard_node.py',
            name='proximity_guard',
            namespace=robot_name,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_frame': f'{robot_name}/base_footprint',
            }],
            remappings=[('scan', 'scan_with_opponents')],
        ),
        # Reports the stop signs at the finish to the race manager
        Node(
            package=PACKAGE_NAME,
            executable='stop_sign_node.py',
            name='stop_sign',
            namespace=robot_name,
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'stop_robot': False,
                'detect_distance': 6.0,
            }],
        ),
        # Safety layer: cmd_vel_guarded -> footprint approach check -> cmd_vel
        nav2_node('nav2_collision_monitor', 'collision_monitor'),

    ]


def launch_setup(context, *args, **kwargs):
    with open(LaunchConfiguration('race_config').perform(context)) as f:
        race = yaml.safe_load(f)
    with open(LaunchConfiguration('params_file').perform(context)) as f:
        nav2_params = yaml.safe_load(f)

    race_robots = [robot['name'] for robot in race['robots']]
    actions = []
    for index, name in enumerate(race_robots):
        params_file = write_robot_params(nav2_params, name, race.get('max_speed'))
        actions.append(TimerAction(
            period=index * ROBOT_START_INTERVAL,
            actions=robot_nodes(name, params_file, race_robots),
        ))

    # Activates the nodes one after another (see lifecycle_starter_node.py)
    actions.append(Node(
        package=PACKAGE_NAME,
        executable='lifecycle_starter_node.py',
        name='navigation_starter',
        output='screen',
        parameters=[{
            'node_names': [f'{name}/{node}' for name in race_robots for node in LIFECYCLE_NODES],
            'ready_message': 'Navigation is ready, the race manager can be started.',
        }],
    ))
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
            description='Nav2 parameters of one robot, adapted to every race robot'),
        OpaqueFunction(function=launch_setup),
    ])