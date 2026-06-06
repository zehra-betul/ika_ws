import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # 1. PointCloud to LaserScan Node
    # Gazebo'dan gelen /points (PointCloud2) verisini /scan (LaserScan) yapar.
    pointcloud_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[
            ('/cloud_in', '/points'),
            ('/scan', '/scan'),
        ],
        parameters=[{
            'target_frame': 'laser_frame', 
            'transform_tolerance': 0.15,
            'min_height': -0.1, #-0.085, 
            'max_height': 0.1, #0.085, 
            'angle_min': -3.1415,
            'angle_max': 3.1415,
            'range_min': 0.3,
            'range_max': 10.0,
            'use_inf': True,
            'inf_epsilon': 1.0,
            'use_sim_time': True,
        }]
    )

    # 2. SLAM Toolbox Node
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory('ika'), 'config', 'mapper_params_localization.yaml'),
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([
        #pointcloud_to_laserscan_node,
        slam_toolbox_node
    ])