"""
Spawns one ika robot into a running Gazebo and starts the ROS nodes of that robot.

Everything that belongs to the robot lives in the namespace /<robot_name> and every TF
frame of the robot starts with "<robot_name>/", so several robots share one TF tree:
    nodes:  /<robot_name>/robot_state_publisher, joint_state_publisher, ekf_filter_node
    topics: /<robot_name>/cmd_vel, odom, scan, imu/data, odometry/filtered, ...
    frames: <robot_name>/odom -> <robot_name>/base_footprint -> <robot_name>/base_link ...
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import xacro


PACKAGE_NAME = 'ika'


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory(PACKAGE_NAME)

    robot_name = LaunchConfiguration('robot_name').perform(context)
    chassis_color = LaunchConfiguration('chassis_color').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    prefix = f'{robot_name}/'

    # The URDF puts the Gazebo plugins into /<robot_name> and prefixes their frames
    xacro_file = os.path.join(pkg_share, 'description', 'ika_tracked.urdf.xacro')
    robot_description = xacro.process_file(
        xacro_file,
        mappings={'robot_name': robot_name, 'chassis_color': chassis_color},
    ).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot_name,
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            # Link names in the URDF stay the same, the published TF frames get the prefix
            'frame_prefix': prefix,
        }],
    )

    # Publishes the wheel joint states so the wheel frames exist in TF
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        namespace=robot_name,
        parameters=[{'use_sim_time': use_sim_time}],
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        namespace=robot_name,
        arguments=[
            '-topic', f'/{robot_name}/robot_description',
            '-entity', robot_name,
            # Safety net: Gazebo also puts every plugin of this model (diff drive, sensors
            # and any plugin added later) into /<robot_name>
            '-robot_namespace', robot_name,
            '-x', LaunchConfiguration('x').perform(context),
            '-y', LaunchConfiguration('y').perform(context),
            '-z', LaunchConfiguration('z').perform(context),
            '-Y', LaunchConfiguration('yaw').perform(context),
        ],
        output='screen',
    )

    # Same filter settings as the single robot, only the frames get the robot prefix.
    # Topics in ekf.yaml are relative, so they resolve inside /<robot_name>.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        namespace=robot_name,
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'ekf.yaml'),
            {
                'use_sim_time': use_sim_time,
                'odom_frame': prefix + 'odom',
                'world_frame': prefix + 'odom',
                'base_link_frame': prefix + 'base_footprint',
            },
        ],
    )

    return [robot_state_publisher, joint_state_publisher, spawn_entity, ekf_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='ika1',
            description='Namespace, TF frame prefix and Gazebo entity name of the robot'),
        DeclareLaunchArgument('x', default_value='0.0', description='Start x [m], Gazebo world'),
        DeclareLaunchArgument('y', default_value='0.0', description='Start y [m], Gazebo world'),
        DeclareLaunchArgument('z', default_value='0.5', description='Drop height [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Start yaw [rad]'),
        DeclareLaunchArgument(
            'chassis_color', default_value='Blue',
            description='Gazebo material name of the chassis: Blue, Orange, Green, Red, Yellow'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])