"""Launch file to visualize the rpi_bot URDF in RViz2 with robot_state_publisher."""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('rpi_bot_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')

    try:
        bringup_share = get_package_share_directory('rpi_bot_bringup')
        default_controllers_yaml = os.path.join(bringup_share, 'config', 'controllers.yaml')
    except PackageNotFoundError:
        default_controllers_yaml = '/dev/null'

    use_sim = LaunchConfiguration('use_sim')
    use_gui = LaunchConfiguration('use_gui')
    use_rviz = LaunchConfiguration('use_rviz')
    controllers_yaml = LaunchConfiguration('controllers_yaml')

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' use_sim:=',
            use_sim,
            ' controllers_yaml:=',
            controllers_yaml,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim',
            default_value='false',
            description='Use simulation hardware plugin when true',
        ),
        DeclareLaunchArgument(
            'use_gui',
            default_value='true',
            description='Launch joint_state_publisher_gui instead of joint_state_publisher',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 for visualization',
        ),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=default_controllers_yaml,
            description='Path to controllers YAML passed to Gazebo ros2_control plugin',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            condition=IfCondition(use_gui),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            condition=UnlessCondition(use_gui),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(use_rviz),
        ),
    ])
