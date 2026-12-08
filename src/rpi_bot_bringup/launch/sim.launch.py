"""Gazebo Harmonic simulation bringup for rpi_bot with RTAB-Map SLAM, EKF, and Nav2."""

import atexit
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


POSE_PUBLISHER_SNIPPET = """
  <gazebo>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_link_pose>false</publish_link_pose>
      <publish_nested_model_pose>true</publish_nested_model_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
      <update_frequency>20</update_frequency>
    </plugin>
  </gazebo>
</robot>"""


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def _prepare_sim_nav2_yaml_scan_only(base_yaml_path: str) -> str:
    with open(base_yaml_path, 'r', encoding='utf-8') as f:
        params = yaml.safe_load(f)

    try:
        obs_layer = params['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
        sources = str(obs_layer.get('observation_sources', 'scan')).split()
        obs_layer['observation_sources'] = ' '.join(s for s in sources if s != 'camera_cloud') or 'scan'
    except (KeyError, TypeError):
        pass
    try:
        cm_params = params['collision_monitor']['ros__parameters']
        sources = cm_params.get('observation_sources', ['scan'])
        if isinstance(sources, list):
            cm_params['observation_sources'] = [s for s in sources if s != 'camera_cloud'] or ['scan']
        cm_params['camera_cloud']['enabled'] = False
    except (KeyError, TypeError):
        pass

    tmp = tempfile.NamedTemporaryFile(mode='w', suffix='_nav2_sim.yaml', delete=False, encoding='utf-8')
    yaml.safe_dump(params, tmp, sort_keys=False)
    tmp.close()
    atexit.register(lambda path=tmp.name: os.path.exists(path) and os.unlink(path))
    return tmp.name


def _launch_setup(context, *_args, **_kwargs):
    pkg_bringup = get_package_share_directory('rpi_bot_bringup')
    pkg_description = get_package_share_directory('rpi_bot_description')

    headless = _as_bool(LaunchConfiguration('headless').perform(context))
    use_rviz = _as_bool(LaunchConfiguration('use_rviz').perform(context))
    use_rgbd_odom = _as_bool(LaunchConfiguration('use_rgbd_odom').perform(context))
    enable_depth_obstacles = _as_bool(LaunchConfiguration('enable_depth_obstacles').perform(context))
    depth_decimation = LaunchConfiguration('depth_decimation').perform(context)
    cloud_topic = LaunchConfiguration('cloud_topic').perform(context)
    world_arg = LaunchConfiguration('world').perform(context)

    if os.path.isabs(world_arg) or os.path.exists(world_arg):
        world_path = world_arg
    else:
        world_path = os.path.join(pkg_bringup, 'worlds', world_arg)

    xacro_file = os.path.join(pkg_description, 'urdf', 'robot.urdf.xacro')
    controllers_yaml = os.path.join(pkg_bringup, 'config', 'controllers.yaml')
    gz_bridge_yaml = os.path.join(pkg_bringup, 'config', 'gz_bridge.yaml')
    base_nav2_yaml = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')
    nav2_params_yaml = (
        base_nav2_yaml
        if enable_depth_obstacles
        else _prepare_sim_nav2_yaml_scan_only(base_nav2_yaml)
    )
    nav_stack_launch = os.path.join(pkg_bringup, 'launch', 'navigation_stack.launch.py')

    robot_description = subprocess.check_output(
        [
            'xacro',
            xacro_file,
            'use_sim:=true',
            f'controllers_yaml:={controllers_yaml}',
        ],
        text=True,
    )
    # Attach Gazebo PosePublisher so /model/rpi_bot/pose is bridged to /ground_truth/tf
    # without modifying rpi_bot_description.
    if '</robot>' in robot_description:
        robot_description = robot_description.replace('</robot>', POSE_PUBLISHER_SNIPPET, 1)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    gz_cmd = ['gz', 'sim', '-s', '-r', '--headless-rendering', world_path] if headless else [
        'gz', 'sim', '-r', world_path
    ]
    gz_sim = ExecuteProcess(
        cmd=gz_cmd,
        output='screen',
        on_exit=Shutdown(),
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_rpi_bot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'rpi_bot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.05',
        ],
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': gz_bridge_yaml, 'use_sim_time': True}],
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
            'use_sim_time': 'true',
            'use_rgbd_odom': 'true' if use_rgbd_odom else 'false',
            'use_rviz': 'true' if (use_rviz and not headless) else 'false',
            'delete_db_on_start': 'true',
            'scan_topic': '/scan',
            'rgb_topic': '/camera/image_raw',
            'depth_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/camera_info',
            'enable_depth_obstacles': 'true' if enable_depth_obstacles else 'false',
            'depth_decimation': depth_decimation,
            'depth_approx_sync': 'false',
            'cloud_topic': cloud_topic,
            'nav2_params_yaml': nav2_params_yaml,
        }.items(),
    )

    return [
        robot_state_publisher,
        gz_sim,
        gz_bridge,
        spawn_entity,
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_entity,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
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
            'headless',
            default_value='false',
            description='Run Gazebo Harmonic server only with headless rendering',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 when headless is false',
        ),
        DeclareLaunchArgument(
            'use_rgbd_odom',
            default_value='true',
            description='Run RGB-D visual odometry in addition to LiDAR ICP odometry',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='closed_room.sdf',
            description='SDF world filename inside rpi_bot_bringup/worlds or absolute path',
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
            'cloud_topic',
            default_value='/camera/cloud',
            description='Output PointCloud2 topic from depth_point_cloud',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
