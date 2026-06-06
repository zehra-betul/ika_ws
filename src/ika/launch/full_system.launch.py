import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'ika'
    pkg_share = get_package_share_directory(package_name)

    # ------------------------------------------------------------------ #
    #  Argümanlar                                                          #
    # ------------------------------------------------------------------ #

    # Dünya dosyası
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_share, 'worlds', 'ika.world'),
        description='Gazebo dünya dosyası',
    )

    # SLAM modu: mapping veya localization
    declare_slam_mode = DeclareLaunchArgument(
        'slam_mode',
        default_value='mapping',
        description='"mapping" → harita çıkar | "localization" → kayıtlı haritayı kullan',
    )

    # Nav2 aç/kapat
    declare_nav2 = DeclareLaunchArgument(
        'nav2',
        default_value='false',
        description='"true" → Nav2 başlat (localization modunda kullan)',
    )

    # Kaydedilmiş harita (localization + nav2 modunda gerekli)
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_share, 'maps', 'ika_map.yaml'),
        description='Kayıtlı harita dosyası (.yaml)',
    )

    world      = LaunchConfiguration('world')
    slam_mode  = LaunchConfiguration('slam_mode')
    nav2       = LaunchConfiguration('nav2')
    map_file   = LaunchConfiguration('map')

    # ------------------------------------------------------------------ #
    #  1 ─ RSP  (t = 0s)                                                  #
    # ------------------------------------------------------------------ #
    rsp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    # ------------------------------------------------------------------ #
    #  2 ─ Gazebo + spawn + EKF + kup_hareket  (t = 0s)                  #
    # ------------------------------------------------------------------ #
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch', 'gazebo.launch.py',
            )
        ),
        launch_arguments={
            'world': world,
            'use_sim_time': 'true',
        }.items(),
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'my_bot',
            '-x', '1.5',
            '-y', '0',
            '-z', '0.5',
            '-Y', '3.1415',
        ],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ],
    )

    kup_kontrol = Node(
        package=package_name,
        executable='kup_hareket.py',
        output='screen',
    )

    # ------------------------------------------------------------------ #
    #  3 ─ pointcloud_to_laserscan  (t = 5s)                              #
    #      Gazebo + spawn bittikten sonra /points topic'i hazır olur      #
    # ------------------------------------------------------------------ #
    pc2ls_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pointcloud_to_laserscan',
                remappings=[
                    ('/cloud_in', '/points'),
                    ('/scan', '/scan'),
                ],
                parameters=[{
                    'target_frame':        'laser_frame',
                    'transform_tolerance':  0.01,
                    'min_height':          -0.085,
                    'max_height':           0.085,
                    'angle_min':           -3.1415,
                    'angle_max':            3.1415,
                    'range_min':            0.3,
                    'range_max':           10.0,
                    'use_inf':              True,
                    'inf_epsilon':          1.0,
                    'use_sim_time':         True,
                }],
                output='screen',
            )
        ],
    )

    # ------------------------------------------------------------------ #
    #  4 ─ SLAM Toolbox  (t = 7s)                                         #
    #      slam_mode argümanına göre mapping veya localization config      #
    #      seçilir. OpaqueFunction ile runtime'da karar verilir.          #
    # ------------------------------------------------------------------ #
    def slam_node_selector(context, *args, **kwargs):
        mode = context.launch_configurations.get('slam_mode', 'mapping')

        if mode == 'localization':
            config_file = os.path.join(
                pkg_share, 'config', 'mapper_params_localization.yaml'
            )
        else:
            config_file = os.path.join(
                pkg_share, 'config', 'mapper_params_online_async.yaml'
            )

        node = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                config_file,
                {'use_sim_time': True},
            ],
        )
        return [node]

    slam_node = TimerAction(
        period=7.0,
        actions=[OpaqueFunction(function=slam_node_selector)],
    )

    # ------------------------------------------------------------------ #
    #  5 ─ Nav2  (t = 12s, sadece nav2:=true ise)                        #
    #      SLAM localization modunda harita yüklendikten sonra başlar     #
    # ------------------------------------------------------------------ #
    nav2_launch = TimerAction(
        period=12.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'params_file':  os.path.join(pkg_share, 'config', 'nav2_params.yaml'),
                    'map':          map_file,
                }.items(),
                condition=IfCondition(nav2),
            )
        ],
    )

    # ------------------------------------------------------------------ #
    #  6 ─ Güvenlik Node'u  (t = 12s, sadece nav2:=true ise)             #
    # ------------------------------------------------------------------ #
    safe_stop = TimerAction(
        period=12.0,
        actions=[
            Node(
                package=package_name,
                executable='safe_stop_node.py',
                name='safe_stop_node',
                parameters=[{'use_sim_time': True}],
                output='screen',
                condition=IfCondition(nav2),
            )
        ],
    )

    # ------------------------------------------------------------------ #
    #  7 ─ RViz2  (t = 9s mapping / t = 14s nav2)                        #
    #      Her iki modda da açılır                                        #
    # ------------------------------------------------------------------ #
    rviz_config = os.path.join(pkg_share, 'rviz', 'full_system.rviz')

    rviz_node = TimerAction(
        period=9.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        ],
    )

    # ------------------------------------------------------------------ #
    #  LaunchDescription                                                   #
    # ------------------------------------------------------------------ #
    return LaunchDescription([
        # Argümanlar
        declare_world,
        declare_slam_mode,
        declare_nav2,
        declare_map,

        # t=0s  — Temel sistem
        rsp_launch,
        gazebo_launch,
        spawn_entity,
        ekf_node,
        kup_kontrol,

        # t=5s  — LiDAR verisi hazır
        pc2ls_node,

        # t=7s  — SLAM (mapping veya localization)
        slam_node,

        # t=9s  — RViz2
        rviz_node,

        # t=12s — Nav2 + Güvenlik (sadece nav2:=true ise)
        nav2_launch,
        safe_stop,
    ])