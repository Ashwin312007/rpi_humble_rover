"""Shared localization, SLAM, Nav2, and optional RViz2 launch stack for rpi_bot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _make_rtabmap_node(
    *,
    delete_db: bool,
    rtabmap_yaml: str,
    use_sim_time_bool: ParameterValue,
    rgb_topic: LaunchConfiguration,
    depth_topic: LaunchConfiguration,
    camera_info_topic: LaunchConfiguration,
    scan_topic: LaunchConfiguration,
) -> Node:
    return Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        condition=(
            IfCondition(LaunchConfiguration('delete_db_on_start'))
            if delete_db
            else UnlessCondition(LaunchConfiguration('delete_db_on_start'))
        ),
        parameters=[rtabmap_yaml, {'use_sim_time': use_sim_time_bool}],
        arguments=['-d'] if delete_db else [],
        remappings=[
            ('rgb/image', rgb_topic),
            ('depth/image', depth_topic),
            ('rgb/camera_info', camera_info_topic),
            ('scan', scan_topic),
            ('odom', '/odometry/filtered'),
            ('map', '/map'),
        ],
    )


def generate_launch_description():
    pkg_bringup = get_package_share_directory('rpi_bot_bringup')
    ekf_yaml = os.path.join(pkg_bringup, 'config', 'ekf.yaml')
    rtabmap_yaml = os.path.join(pkg_bringup, 'config', 'rtabmap.yaml')
    default_nav2_yaml = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(pkg_bringup, 'config', 'rviz_nav.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)
    use_rgbd_odom = LaunchConfiguration('use_rgbd_odom')
    use_rviz = LaunchConfiguration('use_rviz')
    scan_topic = LaunchConfiguration('scan_topic')
    rgb_topic = LaunchConfiguration('rgb_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    enable_depth_obstacles = LaunchConfiguration('enable_depth_obstacles')
    depth_decimation = LaunchConfiguration('depth_decimation')
    depth_approx_sync = LaunchConfiguration('depth_approx_sync')
    cloud_topic = LaunchConfiguration('cloud_topic')
    nav2_params_yaml = LaunchConfiguration('nav2_params_yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock (/clock) when true',
        ),
        DeclareLaunchArgument(
            'use_rgbd_odom',
            default_value='false',
            description='Run RGB-D visual odometry in addition to LiDAR ICP odometry',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 visualization',
        ),
        DeclareLaunchArgument(
            'delete_db_on_start',
            default_value='false',
            description='Clear ~/.ros/rtabmap.db on startup when true',
        ),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='/scan',
            description='2D LaserScan topic name',
        ),
        DeclareLaunchArgument(
            'rgb_topic',
            default_value='/camera/image_raw',
            description='RGB camera image topic name',
        ),
        DeclareLaunchArgument(
            'depth_topic',
            default_value='/camera/depth/image_raw',
            description='Depth image topic name',
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/camera/camera_info',
            description='CameraInfo topic name',
        ),
        DeclareLaunchArgument(
            'enable_depth_obstacles',
            default_value='true',
            description='Convert RGB-D depth images to PointCloud2 for 3D obstacle avoidance when true',
        ),
        DeclareLaunchArgument(
            'depth_decimation',
            default_value='4',
            description='Depth image decimation factor for rtabmap_util/point_cloud_xyz',
        ),
        DeclareLaunchArgument(
            'depth_approx_sync',
            default_value='false',
            description='Use approximate time synchronization for depth image and CameraInfo',
        ),
        DeclareLaunchArgument(
            'cloud_topic',
            default_value='/camera/cloud',
            description='Output PointCloud2 topic from depth_point_cloud',
        ),
        DeclareLaunchArgument(
            'nav2_params_yaml',
            default_value=default_nav2_yaml,
            description='Path to Nav2 parameters YAML file',
        ),
        Node(
            package='rtabmap_odom',
            executable='icp_odometry',
            name='icp_odometry',
            output='screen',
            parameters=[rtabmap_yaml, {'use_sim_time': use_sim_time_bool}],
            remappings=[
                ('scan', scan_topic),
                ('odom', '/odom_lidar'),
            ],
        ),
        Node(
            package='rtabmap_odom',
            executable='rgbd_odometry',
            name='rgbd_odometry',
            output='screen',
            condition=IfCondition(use_rgbd_odom),
            parameters=[rtabmap_yaml, {'use_sim_time': use_sim_time_bool}],
            remappings=[
                ('rgb/image', rgb_topic),
                ('depth/image', depth_topic),
                ('rgb/camera_info', camera_info_topic),
                ('odom', '/odom_visual'),
            ],
        ),
        Node(
            package='rtabmap_util',
            executable='point_cloud_xyz',
            name='depth_point_cloud',
            output='screen',
            condition=IfCondition(enable_depth_obstacles),
            parameters=[{
                'use_sim_time': use_sim_time_bool,
                'decimation': ParameterValue(depth_decimation, value_type=int),
                'voxel_size': 0.08,
                'min_depth': 0.15,
                'max_depth': 4.0,
                'approx_sync': ParameterValue(depth_approx_sync, value_type=bool),
            }],
            remappings=[
                ('depth/image', depth_topic),
                ('depth/camera_info', camera_info_topic),
                ('cloud', cloud_topic),
            ],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_yaml, {'use_sim_time': use_sim_time_bool}],
        ),
        _make_rtabmap_node(
            delete_db=True,
            rtabmap_yaml=rtabmap_yaml,
            use_sim_time_bool=use_sim_time_bool,
            rgb_topic=rgb_topic,
            depth_topic=depth_topic,
            camera_info_topic=camera_info_topic,
            scan_topic=scan_topic,
        ),
        _make_rtabmap_node(
            delete_db=False,
            rtabmap_yaml=rtabmap_yaml,
            use_sim_time_bool=use_sim_time_bool,
            rgb_topic=rgb_topic,
            depth_topic=depth_topic,
            camera_info_topic=camera_info_topic,
            scan_topic=scan_topic,
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_params_yaml],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_params_yaml],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_params_yaml],
            remappings=[('cmd_vel', 'cmd_vel_smoothed')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_params_yaml],
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_params_yaml],
            remappings=[
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', 'cmd_vel_smoothed'),
            ],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[nav2_params_yaml],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time_bool,
                'autostart': True,
                'bond_timeout': 10.0,
                'attempt_respawn_reconnection': True,
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'velocity_smoother',
                    'collision_monitor',
                ],
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(use_rviz),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time_bool}],
        ),
    ])
