"""Pytest suite validating xacro expansion and URDF contents for rpi_bot_description."""

import math
import os
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import yaml


EXPECTED_LINKS = {
    'base_footprint',
    'base_link',
    'left_wheel_link',
    'right_wheel_link',
    'caster_wheel_link',
    'lidar_link',
    'camera_link',
    'camera_optical_frame',
}

EXPECTED_JOINTS = {
    'base_footprint_joint': ('fixed', 'base_footprint', 'base_link'),
    'left_wheel_joint': ('continuous', 'base_link', 'left_wheel_link'),
    'right_wheel_joint': ('continuous', 'base_link', 'right_wheel_link'),
    'caster_wheel_joint': ('fixed', 'base_link', 'caster_wheel_link'),
    'lidar_joint': ('fixed', 'base_link', 'lidar_link'),
    'camera_joint': ('fixed', 'base_link', 'camera_link'),
    'camera_optical_joint': ('fixed', 'camera_link', 'camera_optical_frame'),
}


def _run_xacro(use_sim: bool, extra_args: list[str] | None = None) -> ET.Element:
    pkg_share = get_package_share_directory('rpi_bot_description')
    xacro_path = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    cmd = [
        'xacro',
        xacro_path,
        f'use_sim:={"true" if use_sim else "false"}',
        'controllers_yaml:=/tmp/test_controllers.yaml',
    ]
    if extra_args:
        cmd.extend(extra_args)
    result = subprocess.run(cmd, check=True, capture_output=True, text=True)
    return ET.fromstring(result.stdout)


def _assert_common_structure(root: ET.Element) -> None:
    links = {elem.attrib['name']: elem for elem in root.findall('link')}
    assert EXPECTED_LINKS.issubset(links.keys())

    joints = {elem.attrib['name']: elem for elem in root.findall('joint')}
    for joint_name, (expected_type, expected_parent, expected_child) in EXPECTED_JOINTS.items():
        assert joint_name in joints, f'Missing joint: {joint_name}'
        joint = joints[joint_name]
        assert joint.attrib['type'] == expected_type
        assert joint.find('parent').attrib['link'] == expected_parent
        assert joint.find('child').attrib['link'] == expected_child

    # Check wheel axes and key frame transforms
    for wheel_joint in ('left_wheel_joint', 'right_wheel_joint'):
        axis = joints[wheel_joint].find('axis')
        assert axis is not None
        assert axis.attrib['xyz'] == '0 1 0'

    dims_path = os.path.join(
        get_package_share_directory('rpi_bot_description'), 'config', 'dimensions.yaml'
    )
    with open(dims_path, 'r', encoding='utf-8') as f:
        dims = yaml.safe_load(f)

    footprint_xyz = [
        float(v) for v in joints['base_footprint_joint'].find('origin').attrib['xyz'].split()
    ]
    assert math.isclose(footprint_xyz[2], dims['wheel_radius'], abs_tol=1e-6)

    caster_xyz = [
        float(v) for v in joints['caster_wheel_joint'].find('origin').attrib['xyz'].split()
    ]
    assert math.isclose(caster_xyz[0], dims['caster_offset_x'], abs_tol=1e-6)
    assert math.isclose(caster_xyz[2], -dims['wheel_radius'] + dims['caster_radius'], abs_tol=1e-6)

    optical_rpy = [
        float(v) for v in joints['camera_optical_joint'].find('origin').attrib['rpy'].split()
    ]
    assert math.isclose(optical_rpy[0], -math.pi / 2.0, abs_tol=1e-5)
    assert math.isclose(optical_rpy[1], 0.0, abs_tol=1e-5)
    assert math.isclose(optical_rpy[2], -math.pi / 2.0, abs_tol=1e-5)

    # Check ros2_control joint interfaces
    rc = root.find('ros2_control')
    assert rc is not None
    rc_joints = {elem.attrib['name']: elem for elem in rc.findall('joint')}
    for jname in ('left_wheel_joint', 'right_wheel_joint'):
        assert jname in rc_joints
        cmd_ifaces = [c.attrib['name'] for c in rc_joints[jname].findall('command_interface')]
        state_ifaces = [s.attrib['name'] for s in rc_joints[jname].findall('state_interface')]
        assert cmd_ifaces == ['velocity']
        assert set(state_ifaces) == {'position', 'velocity'}


def test_urdf_sim():
    root = _run_xacro(use_sim=True)
    _assert_common_structure(root)

    plugin = root.find('./ros2_control/hardware/plugin')
    assert plugin is not None
    assert plugin.text.strip() == 'gz_ros2_control/GazeboSimSystem'

    # Gazebo plugin
    gz_plugins = root.findall('./gazebo/plugin')
    assert len(gz_plugins) == 1
    assert gz_plugins[0].attrib['filename'] == 'gz_ros2_control-system'
    assert gz_plugins[0].attrib['name'] == 'gz_ros2_control::GazeboSimROS2ControlPlugin'
    params_elem = gz_plugins[0].find('parameters')
    assert params_elem is not None
    assert params_elem.text.strip() == '/tmp/test_controllers.yaml'

    # Sensors and friction
    gazebo_refs = {elem.attrib.get('reference'): elem for elem in root.findall('./gazebo')}
    assert gazebo_refs['left_wheel_link'].find('mu1').text.strip() == '1.0'
    assert gazebo_refs['right_wheel_link'].find('mu1').text.strip() == '1.0'
    assert gazebo_refs['caster_wheel_link'].find('mu1').text.strip() == '0.001'

    lidar_sensor = gazebo_refs['lidar_link'].find('sensor')
    assert lidar_sensor is not None
    assert lidar_sensor.attrib['type'] == 'gpu_lidar'
    assert lidar_sensor.find('gz_frame_id').text.strip() == 'lidar_link'
    assert lidar_sensor.find('topic').text.strip() == 'scan'
    assert lidar_sensor.find('update_rate').text.strip() == '10'

    cam_sensor = gazebo_refs['camera_link'].find('sensor')
    assert cam_sensor is not None
    assert cam_sensor.attrib['type'] == 'rgbd_camera'
    assert cam_sensor.find('gz_frame_id').text.strip() == 'camera_optical_frame'
    assert cam_sensor.find('topic').text.strip() == 'camera'
    assert cam_sensor.find('update_rate').text.strip() == '15'


def test_urdf_real_hardware():
    root = _run_xacro(use_sim=False)
    _assert_common_structure(root)

    hw = root.find('./ros2_control/hardware')
    assert hw is not None
    assert hw.find('plugin').text.strip() == 'rpi_bot_hardware/RpiDiffDriveHardware'

    params = {p.attrib['name']: p.text.strip() for p in hw.findall('param')}
    expected_params = {
        'driver_type': 'l298n_dual_pwm',
        'gpio_chip': '-1',
        'pwm_frequency': '1000',
        'max_wheel_rad_s': '15.0',
        'left_in1_pin': '17',
        'left_in2_pin': '27',
        'left_pwm_pin': '12',
        'right_in1_pin': '22',
        'right_in2_pin': '23',
        'right_pwm_pin': '13',
        'left_en_pin': '-1',
        'right_en_pin': '-1',
    }
    for key, val in expected_params.items():
        assert params.get(key) == val

    # Gazebo blocks should not be active when use_sim:=false
    assert root.findall('./gazebo') == []


def test_urdf_real_hardware_overrides():
    root = _run_xacro(
        use_sim=False,
        extra_args=['driver_type:=bts7960_dual_pwm', 'gpio_chip:=4'],
    )
    hw = root.find('./ros2_control/hardware')
    assert hw is not None
    params = {p.attrib['name']: p.text.strip() for p in hw.findall('param')}
    assert params.get('driver_type') == 'bts7960_dual_pwm'
    assert params.get('gpio_chip') == '4'
