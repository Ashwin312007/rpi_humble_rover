# Rpi_bot

Beginner-friendly, end-to-end ROS 2 Jazzy navigation and SLAM stack for an encoderless 2WD differential-drive robot running on **Raspberry Pi 5** (Ubuntu 24.04 LTS Noble) and simulated in **Gazebo Harmonic (`gz-sim8`)**.

---

## Table of Contents

1. [Architecture Overview](#architecture-overview)
2. [Workspace Packages](#workspace-packages)
3. [Step 1: Clone or Copy the Repository](#step-1-clone-or-copy-the-repository)
4. [Step 2: Install Dependencies (Ubuntu 24.04 + ROS 2 Jazzy)](#step-2-install-dependencies-ubuntu-2404--ros-2-jazzy)
5. [Step 3: Raspberry Pi 5 GPIO Permissions & Pin Mapping](#step-3-raspberry-pi-5-gpio-permissions--pin-mapping)
6. [Step 4: Build & Run Unit Tests](#step-4-build--run-unit-tests)
7. [Step 5: Gazebo Harmonic Simulation & Automated Verification](#step-5-gazebo-harmonic-simulation--automated-verification)
8. [Step 6: Real Raspberry Pi 5 Bringup](#step-6-real-raspberry-pi-5-bringup)
9. [Step 7: Mapping to Autonomous Navigation Workflow](#step-7-mapping-to-autonomous-navigation-workflow)

---

## Architecture Overview

- **Mechanical layout** (`src/rpi_bot_description/config/dimensions.yaml`):
  - Encoderless 2WD differential-drive chassis (`0.40` m × `0.40` m × `0.08` m) with a passive rear caster (`caster_radius: 0.015` m, `caster_offset_x: -0.16` m).
  - Wheel radius: `0.033` m; wheel separation: `0.42` m.
  - 2D LiDAR at `(0.0, 0.0, 0.075)` m relative to `base_link` (`10.8` cm scan plane above ground) and front RGB-D camera at `(0.18, 0.0, 0.035)` m.
- **Control (`ros2_control`)**:
  - `diff_drive_controller/DiffDriveController` configured with `open_loop: true`, `enable_odom_tf: false`, and ROS 2 Jazzy `geometry_msgs/msg/TwistStamped` `/cmd_vel` input (`src/rpi_bot_bringup/config/controllers.yaml`).
  - Hardware plugin `rpi_bot_hardware/RpiDiffDriveHardware` using `liblgpio` with automatic `pinctrl-rp1` detection (`gpio_chip: -1`), supporting `l298n_dual_pwm` (L298N with ENA/ENB 5V jumpers ON — 4 GPIO pins total, default), `in1_in2_pwm` (L298N / TB6612 with separate PWM pins), and `bts7960_dual_pwm` (BTS7960). Builds in dry-run mock mode when `liblgpio-dev` is not installed.
- **Encoderless Odometry & Sensor Fusion**:
  - `rtabmap_odom` `icp_odometry` converts 2D `/scan` into `/odom_lidar` (`publish_tf: false`).
  - Optional `rtabmap_odom` `rgbd_odometry` converts RGB-D images into `/odom_visual` when `use_rgbd_odom:=true`.
  - `robot_localization` `ekf_filter_node` (`two_d_mode: true`, `src/rpi_bot_bringup/config/ekf.yaml`) fuses `/odom_lidar` (and `/odom_visual` when active) to publish `/odometry/filtered` and the `odom -> base_footprint` TF.
- **SLAM**:
  - `rtabmap_slam` `rtabmap` (`Reg/Force3DoF: "true"`, `Grid/Sensor: "0"`, `src/rpi_bot_bringup/config/rtabmap.yaml`) builds `/map`, publishes the `map -> odom` TF, and saves the database to `~/.ros/rtabmap.db`.
- **Navigation & Dynamic Obstacle Avoidance**:
  - Nav2 (`src/rpi_bot_bringup/config/nav2_params.yaml`) with `enable_stamped_cmd_vel: true`:
    `controller_server` (`nav2_mppi_controller::MPPIController`, RPi 5 tuned `batch_size: 500`, `time_steps: 25`, `CostCritic`, `PathAlignCritic`) → `cmd_vel_nav` → `velocity_smoother` → `cmd_vel_smoothed` → `collision_monitor` (`PolygonSlow` `0.40` + `PolygonStop`) → `/cmd_vel`.
  - 3D + 2D obstacle fusion: `rtabmap_util/point_cloud_xyz` converts decimated RGB-D depth images into `/camera/cloud`, fused with 2D LiDAR `/scan` in `local_costmap` (`10.0 Hz`, `inflation_radius: 0.60`, `min_obstacle_height: 0.12` m) and `collision_monitor` so the robot reacts to walking people above the `10.8` cm LiDAR scan plane.

---

## Workspace Packages

| Package | Path | Purpose |
| --- | --- | --- |
| `rpi_bot_description` | `src/rpi_bot_description` | Xacro URDF (`robot.urdf.xacro`), dimensions (`dimensions.yaml`), inertial macros, `ros2_control` and Gazebo Harmonic sensor/controller plugins, RViz display launch, URDF pytest checks |
| `rpi_bot_hardware` | `src/rpi_bot_hardware` | `rpi_bot_hardware/RpiDiffDriveHardware` `SystemInterface` plugin (`liblgpio` + dry-run mock mode) and C++ GTest suite |
| `rpi_bot_bringup` | `src/rpi_bot_bringup` | Gazebo Harmonic simulation (`sim.launch.py`), real RPi 5 bringup (`robot.launch.py`), shared Nav2/EKF/RTAB-Map stack (`navigation_stack.launch.py`), `closed_room.sdf` & `walking_people.sdf` worlds, and `verify_nav2_sim.py` / `verify_people_avoidance.py` |

---

## Step 1: Clone or Copy the Repository

On your development PC (for simulation) and/or on your Raspberry Pi 5 (for real hardware):

```bash
git clone https://github.com/Ashwin312007/rpi_humble_rover.git Rpi_bot
cd Rpi_bot
```

If you are working offline or transferring from another machine, copy the entire `Rpi_bot` directory onto the target Ubuntu 24.04 machine and `cd Rpi_bot`.

---

## Step 2: Install Dependencies (Ubuntu 24.04 + ROS 2 Jazzy)

Make sure ROS 2 Jazzy is already installed, then install the required control, Gazebo bridge, RTAB-Map SLAM, Nav2, and Raspberry Pi 5 GPIO packages:

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros2-control \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-rtabmap-ros \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  liblgpio-dev
```

> **Note**: `liblgpio-dev` is required on the Raspberry Pi 5 for real GPIO/PWM motor control. On a desktop PC without `liblgpio-dev`, `rpi_bot_hardware` still builds in dry-run mock mode, though installing all packages above keeps the environment identical.

---

## Step 3: Raspberry Pi 5 GPIO Permissions & Pin Mapping

*(Skip this section if you are only running Gazebo simulation on a desktop PC.)*

1. Grant your Linux user access to `/dev/gpiochip*` by adding yourself to the `gpio` group:

   ```bash
   sudo usermod -aG gpio "$USER"
   ```

2. **Log out and log back in** (or reboot the Raspberry Pi 5) for the new group membership to take effect.

3. Wire your **L298N** motor driver (default `l298n_dual_pwm`, no Enable pins, no wheel encoders) to the Raspberry Pi 5 40-pin header:

| L298N Pin | Raspberry Pi 5 (BCM / Physical) | `ros2_control` Parameter |
| --- | --- | --- |
| `IN1` (Left Motor +) | `GPIO 17` (Pin 11) | `left_in1_pin` |
| `IN2` (Left Motor -) | `GPIO 27` (Pin 13) | `left_in2_pin` |
| `IN3` (Right Motor +) | `GPIO 22` (Pin 15) | `right_in1_pin` |
| `IN4` (Right Motor -) | `GPIO 23` (Pin 16) | `right_in2_pin` |
| `GND` | `GND` (Pin 9 / Pin 14) | — |
| `ENA` / `ENB` | Keep 5V jumpers ON (unused) | — |

4. Full `ros2_control` hardware parameters defined in `src/rpi_bot_description/urdf/ros2_control.xacro`:

| Parameter | Default | Description |
| --- | --- | --- |
| `driver_type` | `l298n_dual_pwm` | `l298n_dual_pwm` (L298N with ENA/ENB jumpers ON: dual-PWM on `*_in1_pin`/`*_in2_pin`, ignores `*_pwm_pin`/`*_en_pin`), `in1_in2_pwm` (L298N / TB6612: 2 direction pins + 1 PWM pin per motor), or `bts7960_dual_pwm` (BTS7960: uses `left_rpwm_pin`/`left_lpwm_pin` and `right_rpwm_pin`/`right_lpwm_pin`, falling back to `*_in1_pin`/`*_in2_pin`) |
| `gpio_chip` | `-1` | `-1` auto-detects `pinctrl-rp1` on Raspberry Pi 5 across `/dev/gpiochip0..9` |
| `pwm_frequency` | `1000` | Software PWM frequency in Hz (`lgpio`) |
| `max_wheel_rad_s` | `15.0` | Wheel angular speed mapped to 100% PWM duty cycle |
| `left_in1_pin` | `17` | Left motor IN1 (or RPWM fallback in `bts7960_dual_pwm`) |
| `left_in2_pin` | `27` | Left motor IN2 (or LPWM fallback in `bts7960_dual_pwm`) |
| `left_pwm_pin` | `12` | Left motor PWM (used in `in1_in2_pwm`; unused in `l298n_dual_pwm` and `bts7960_dual_pwm`) |
| `right_in1_pin` | `22` | Right motor IN3 / IN1 (or RPWM fallback in `bts7960_dual_pwm`) |
| `right_in2_pin` | `23` | Right motor IN4 / IN2 (or LPWM fallback in `bts7960_dual_pwm`) |
| `right_pwm_pin` | `13` | Right motor PWM (used in `in1_in2_pwm`; unused in `l298n_dual_pwm` and `bts7960_dual_pwm`) |
| `left_en_pin` / `right_en_pin` | `-1` / `-1` | Optional motor enable / standby pins (`-1` disables) |

---

## Step 4: Build & Run Unit Tests

From inside the `Rpi_bot` workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

After the build and tests succeed, source the workspace overlay in every terminal you open:

```bash
source install/setup.bash
```

---

## Step 5: Gazebo Harmonic Simulation & Automated Verification

### Option A: Interactive GUI Simulation (Static Room)

Launches Gazebo Harmonic (`closed_room.sdf`), `ros_gz_bridge`, `ros2_control`, EKF, RTAB-Map SLAM, Nav2, and RViz2:

```bash
ros2 launch rpi_bot_bringup sim.launch.py
```

### Option B: Interactive GUI Simulation (Walking Pedestrian Avoidance)

Launches the `walking_people.sdf` world containing a moving `pedestrian_1` (`TrajectoryFollower` plugin) to test 3D depth cloud + LiDAR obstacle avoidance:

```bash
ros2 launch rpi_bot_bringup sim.launch.py world:=walking_people.sdf
```

### Option C: Automated Headless Verification Tests

Run the automated end-to-end verification suites to validate `/clock`, `ros2_control`, TF tree integrity, EKF drift, and autonomous `NavigateToPose` execution:

1. **Static room Nav2 verification (`closed_room.sdf`)**:

   ```bash
   # Terminal 1
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch rpi_bot_bringup sim.launch.py headless:=true use_rviz:=false

   # Terminal 2
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 run rpi_bot_bringup verify_nav2_sim.py
   ```

2. **Dynamic walking-person avoidance verification (`walking_people.sdf`)**:

   ```bash
   # Terminal 1
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch rpi_bot_bringup sim.launch.py headless:=true use_rviz:=false world:=walking_people.sdf

   # Terminal 2
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 run rpi_bot_bringup verify_people_avoidance.py
   ```

---

## Step 6: Real Raspberry Pi 5 Bringup

1. **Start your physical sensor drivers first** in separate terminals (or your sensor launch file):
   - **2D LiDAR driver** publishing `sensor_msgs/msg/LaserScan` on `/scan` (frame `lidar_link`, or override `scan_topic:=...`).
   - **RGB-D camera driver** publishing:
     - `/camera/image_raw` (`sensor_msgs/msg/Image`)
     - `/camera/depth/image_raw` (`sensor_msgs/msg/Image`)
     - `/camera/camera_info` (`sensor_msgs/msg/CameraInfo`)

2. **Launch the robot hardware, odometry, SLAM, and Nav2 stack** on the Raspberry Pi 5:

   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch rpi_bot_bringup robot.launch.py driver_type:=l298n_dual_pwm gpio_chip:=-1 use_rgbd_odom:=false
   ```

   *(To open RViz2 or the Control GUI, run `ros2 run rpi_bot_bringup nav_gui.py` or RViz2 with `src/rpi_bot_bringup/config/rviz_nav.rviz` on a development PC on the same `ROS_DOMAIN_ID` — ideal when the Pi runs headless Ubuntu Server 24.04 LTS.)*

### `robot.launch.py` Launch Arguments

| Argument | Default | Description |
| --- | --- | --- |
| `use_rgbd_odom` | `false` | Enable RGB-D visual odometry (`rgbd_odometry` → `/odom_visual`) alongside LiDAR ICP odometry |
| `driver_type` | `l298n_dual_pwm` | Motor driver wiring mode (`l298n_dual_pwm`, `in1_in2_pwm`, or `bts7960_dual_pwm`) |
| `gpio_chip` | `-1` | `lgpio` chip index (`-1` auto-detects `pinctrl-rp1`) |
| `scan_topic` | `/scan` | 2D `LaserScan` topic name |
| `rgb_topic` | `/camera/image_raw` | RGB camera image topic name |
| `depth_topic` | `/camera/depth/image_raw` | Depth image topic name |
| `camera_info_topic` | `/camera/camera_info` | `CameraInfo` topic name |
| `enable_depth_obstacles` | `true` | Convert RGB-D depth images into `/camera/cloud` for 3D obstacle avoidance |
| `depth_decimation` | `4` | Depth image decimation factor for `rtabmap_util/point_cloud_xyz` |
| `depth_approx_sync` | `true` | Approximate time sync between depth image and `CameraInfo` (`false` in simulation) |
| `cloud_topic` | `/camera/cloud` | Output `PointCloud2` topic for `local_costmap` and `collision_monitor` |
| `use_rviz` | `false` | Launch RViz2 using `rviz_nav.rviz` |
| `delete_db_on_start` | `false` | Clear `~/.ros/rtabmap.db` on startup when `true` |

---

## Step 7: Mapping to Autonomous Navigation Workflow

Both `sim.launch.py` and `robot.launch.py` run RTAB-Map SLAM and Nav2 together, so you can map an environment and immediately navigate within it:

### 1. Build the Map (`/map`)

1. Launch either the simulation (`sim.launch.py`) or the real robot (`robot.launch.py`).
   - On the real robot, pass `delete_db_on_start:=true` if you want to discard a previous map and start fresh; otherwise RTAB-Map resumes from `~/.ros/rtabmap.db`.
2. Explore the room so the LiDAR and camera observe all walls and corridors:
   - **Option 1 (Teleop)**: Drive manually using a `TwistStamped` teleop publisher on `/cmd_vel` (Jazzy `diff_drive_controller` expects `geometry_msgs/msg/TwistStamped`), for example:
     ```bash
     ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
     ```
   - **Option 2 (Short Goals)**: Click nearby explored/frontier points with **2D Goal Pose** in RViz2 so the robot maps incrementally.
3. RTAB-Map publishes the live occupancy grid on `/map`, broadcasts `map -> odom`, and saves the session database to `~/.ros/rtabmap.db` when shut down cleanly (`Ctrl+C`).

### 2. Navigate End-to-End with Dynamic Obstacle Avoidance

1. **Via Control GUI (`nav_gui.py`)** *(recommended for loading/saving maps & click-to-navigate)*:
   ```bash
   ros2 run rpi_bot_bringup nav_gui.py
   ```
   - Click **Load 2D Map (.yaml)** or **Load RTAB-Map (.db)** to load a saved map, or **Save Current Map** to export `/map`.
   - Left-click and drag anywhere on the map to set a destination and heading arrow (right-drag to pan, scroll wheel to zoom).
2. **Via RViz2**:
   - Click the **2D Goal Pose** button in the top RViz2 toolbar.
   - Click and drag on the `/map` to set your target position and heading.
3. **Via CLI (`navigate_to_pose` action)**:
   ```bash
   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
     "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.8, y: 1.2, z: 0.0}, orientation: {w: 1.0}}}}"
   ```
4. **What happens during navigation**:
   - `planner_server` (`NavfnPlanner`) computes a global path on `/map`.
   - `controller_server` (`MPPIController`) tracks the path while reacting to static walls (`/scan`) and 3D/walking obstacles (`/camera/cloud`) in `local_costmap`.
   - `velocity_smoother` smooths velocity commands (`cmd_vel_smoothed`), and `collision_monitor` enforces `PolygonSlow` (scaling speed by `0.40`) and `PolygonStop` (halting motion on close obstacles) before publishing final `TwistStamped` commands on `/cmd_vel`.
