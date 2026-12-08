"""Real Raspberry Pi 5 hardware bringup for rpi_bot with ros2_control, RTAB-Map, EKF, and Nav2."""

import atexit
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def _set_recursive(data, key: str, value) -> None:
    if isinstance(data, dict):
        for k, v in data.items():
            if k == key:
                data[k] = value
            else:
                _set_recursive(v, key, value)


def _prepare_real_nav2_yaml(
    base_yaml_path: str,
    scan_topic: str,
    cloud_topic: str,
    enable_depth_obstacles: bool,
) -> str:
    with open(base_yaml_path, 'r', encoding='utf-8') as f:
        params = yaml.safe_load(f)

    _set_recursive(params, 'use_sim_time', False)

    # Propagate configurable scan_topic to costmaps and collision monitor.
    try:
        params['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']['scan']['topic'] = scan_topic
    except (KeyError, TypeError):
        pass
    try:
        params['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']['scan']['topic'] = scan_topic
    except (KeyError, TypeError):
        pass
    try:
        params['collision_monitor']['ros__parameters']['scan']['topic'] = scan_topic
    except (KeyError, TypeError):
        pass

    # Propagate cloud_topic and remove camera_cloud when depth obstacles are disabled
    # so collision_monitor does not stall waiting for a disabled PointCloud2 source.
    try:
        obs_layer = params['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
        obs_layer['camera_cloud']['topic'] = cloud_topic
        if not enable_depth_obstacles:
            sources = str(obs_layer.get('observation_sources', 'scan')).split()
            obs_layer['observation_sources'] = ' '.join(s for s in sources if s != 'camera_cloud') or 'scan'
    except (KeyError, TypeError):
        pass
    try:
        cm_params = params['collision_monitor']['ros__parameters']
        cm_params['camera_cloud']['topic'] = cloud_topic
        if not enable_depth_obstacles:
            sources = cm_params.get('observation_sources', ['scan'])
            if isinstance(sources, list):
                cm_params['observation_sources'] = [s for s in sources if s != 'camera_cloud'] or ['scan']
            cm_params['camera_cloud']['enabled'] = False
    except (KeyError, TypeError):
        pass

    tmp = tempfile.NamedTemporaryFile(mode='w', suffix='_nav2_robot.yaml', delete=False, encoding='utf-8')
    yaml.safe_dump(params, tmp, sort_keys=False)
    tmp.close()
    atexit.register(lambda path=tmp.name: os.path.exists(path) and os.unlink(path))
    return tmp.name


def _launch_setup(context, *_args, **_kwargs):
    pkg_bringup = get_package_share_directory('rpi_bot_bringup')
    pkg_description = get_package_share_directory('rpi_bot_description')

    use_rgbd_odom = _as_bool(LaunchConfiguration('use_rgbd_odom').perform(context))
    use_rviz = _as_bool(LaunchConfiguration('use_rviz').perform(context))
    delete_db_on_start = _as_bool(LaunchConfiguration('delete_db_on_start').perform(context))
    driver_type = LaunchConfiguration('driver_type').perform(context)
    gpio_chip = LaunchConfiguration('gpio_chip').perform(context)
    scan_topic = LaunchConfiguration('scan_topic').perform(context)
    rgb_topic = LaunchConfiguration('rgb_topic').perform(context)
    depth_topic = LaunchConfiguration('depth_topic').perform(context)
    camera_info_topic = LaunchConfiguration('camera_info_topic').perform(context)
    enable_depth_obstacles = _as_bool(LaunchConfiguration('enable_depth_obstacles').perform(context))
    depth_decimation = LaunchConfiguration('depth_decimation').perform(context)
    depth_approx_sync = _as_bool(LaunchConfiguration('depth_approx_sync').perform(context))
    cloud_topic = LaunchConfiguration('cloud_topic').perform(context)

    xacro_file = os.path.join(pkg_description, 'urdf', 'robot.urdf.xacro')
    controllers_yaml = os.path.join(pkg_bringup, 'config', 'controllers.yaml')
    base_nav2_yaml = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')
    nav_stack_launch = os.path.join(pkg_bringup, 'launch', 'navigation_stack.launch.py')

    robot_description = subprocess.check_output(
        [
            'xacro',
            xacro_file,
            'use_sim:=false',
            f'controllers_yaml:={controllers_yaml}',
            f'driver_type:={driver_type}',
            f'gpio_chip:={gpio_chip}',
        ],
        text=True,
    )

    nav2_params_yaml = _prepare_real_nav2_yaml(
        base_nav2_yaml, scan_topic, cloud_topic, enable_depth_obstacles
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[controllers_yaml, {'use_sim_time': False}],
        remappings=[
            ('~/robot_description', '/robot_description'),
            ('robot_description', '/robot_description'),
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
    )

    diff_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='diff_drive_controller_spawner',
        output='screen',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
            '--controller-ros-args', '-r ~/cmd_vel:=/cmd_vel',
        ],
    )

    navigation_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_stack_launch),
        launch_arguments={
            'use_sim_time': 'false',
            'use_rgbd_odom': 'true' if use_rgbd_odom else 'false',
            'use_rviz': 'true' if use_rviz else 'false',
            'delete_db_on_start': 'true' if delete_db_on_start else 'false',
            'scan_topic': scan_topic,
            'rgb_topic': rgb_topic,
            'depth_topic': depth_topic,
            'camera_info_topic': camera_info_topic,
            'enable_depth_obstacles': 'true' if enable_depth_obstacles else 'false',
            'depth_decimation': depth_decimation,
            'depth_approx_sync': 'true' if depth_approx_sync else 'false',
            'cloud_topic': cloud_topic,
            'nav2_params_yaml': nav2_params_yaml,
        }.items(),
    )

    return [
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[diff_drive_controller_spawner],
            )
        ),
        navigation_stack,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rgbd_odom',
            default_value='false',
            description='Enable RGB-D visual odometry alongside LiDAR ICP odometry',
        ),
        DeclareLaunchArgument(
            'driver_type',
            default_value='l298n_dual_pwm',
            description='Motor driver wiring mode (l298n_dual_pwm, in1_in2_pwm, or bts7960_dual_pwm)',
        ),
        DeclareLaunchArgument(
            'gpio_chip',
            default_value='-1',
            description='lgpio chip index (-1 auto-detects RPi5 RP1 / RPi4 chip)',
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
            default_value='true',
            description='Use approximate time synchronization for real RGB-D depth image and CameraInfo',
        ),
        DeclareLaunchArgument(
            'cloud_topic',
            default_value='/camera/cloud',
            description='Output PointCloud2 topic from depth_point_cloud',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 for remote/desktop visualization',
        ),
        DeclareLaunchArgument(
            'delete_db_on_start',
            default_value='false',
            description='Clear ~/.ros/rtabmap.db on startup when true',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
