# ROS 2 Robot Modeling & Simulation

**A modular ROS 2 Jazzy workspace for modeling, visualizing and simulating a differential-drive mobile robot, a 2-DOF robotic arm and a mobile manipulator.**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![URDF](https://img.shields.io/badge/Robot%20description-URDF%20%2F%20Xacro-2563EB)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04%20LTS-E95420?logo=ubuntu&logoColor=white)

[Overview](#overview) · [Robot models](#robot-models) · [Architecture](#system-architecture) · [Installation](#installation) · [Running the models](#running-the-models) · [Validation](#validation-and-debugging)

## Overview

This workspace explores the complete robot-description-to-simulation workflow in ROS 2: parameterizing robot geometry, defining kinematic relationships, modeling mass and collision properties, visualizing coordinate frames, and connecting simulated actuators and sensors to ROS topics.

Developed by **Abdulrahman Alsaadi** as part of hands-on ROS 2 Level 2 practice following Edouard Renard's course *ROS 2 for Beginners Level 2 – TF | URDF | RViz | Gazebo*. The repository contains the learning implementations and their mobile-manipulator integration, not a deployed physical robot or a finished autonomous navigation stack.

### Technical highlights

- Modular URDF/Xacro descriptions using reusable wheel and inertia macros, dimensional properties and component includes.
- Kinematic trees with fixed, continuous and revolute joints, including a camera optical frame.
- RViz2 robot-model and TF visualization with interactive joint-state controls.
- Gazebo differential-drive and joint-state publishing systems for the mobile platform.
- Gazebo joint-position controllers for the two-joint arm, reused by the combined mobile manipulator.
- RGB camera sensor with ROS image and camera-info topic bridges.
- XML launch files, YAML bridge configurations, and a configurable SDF simulation world.
- A combined base-and-arm mobile manipulator with shared drive and arm controllers, RGB camera, and unified joint-state feedback.

## Robot models

| Model | Robot description | RViz2 | Gazebo |
| --- | --- | --- | --- |
| Differential-drive mobile robot + camera | [my_robot.urdf.xacro](src/my_robot_description/urdf/my_robot.urdf.xacro) | Visualized | Spawned |
| Standalone 2-DOF robotic arm | [robotics_arm.xacro](src/my_robot_description/urdf/robotics_arm.xacro) | Visualized | Spawned |
| Mobile manipulator | [mobile_manipulator.xacro](src/my_robot_description/urdf/mobile_manipulator.xacro) | Visualized | Spawned |

### 01 — Differential-drive mobile robot

![Differential-drive mobile robot in the furnished Gazebo world with RViz showing its URDF model and TF frames](docs/images/mobile-robot.png)

*Mobile robot — Gazebo simulation (left) and RViz2 robot model with TF frames (right).*

The platform uses two independently driven wheels and a passive spherical support. The wheel joint definitions, geometry, collision models and inertial properties are separated from the simulation plugins.

| Parameter | Modeled value |
| --- | --- |
| Chassis dimensions (L × W × H) | 0.60 × 0.40 × 0.20 m |
| Drive-wheel radius | 0.10 m |
| Drive-wheel width | 0.05 m |
| Wheel separation | 0.45 m |
| Chassis mass | 5.0 kg |
| Camera resolution | 640 × 480 pixels |
| Camera update rate | 20 Hz (configured) |
| Horizontal field of view | 1.396 rad (approximately 80°) |

The Gazebo DiffDrive plugin accepts velocity commands and publishes the odometry-to-base transform. The camera publishes image and calibration information through the bridge.

### 02 — Standalone 2-DOF robotic arm

![Standalone two-joint robotic arm in Gazebo and RViz showing its link frames](docs/images/robotic-arm.webp)

*Standalone arm — the model spawned independently in the same furnished world, with corresponding RViz2 visualization.*

The arm consists of a fixed base, a forearm and a second moving link (hand). Each revolute joint is driven by a Gazebo JointPositionController and its simulated joint state is exposed to ROS.

| Parameter | Modeled value |
| --- | --- |
| Actuated joints | 2 revolute joints |
| Forearm length | 0.30 m |
| Hand link length | 0.30 m |
| Joint position limits | 0 to 1.57 rad (approximately 90°) |
| Control interface | Individual Float64 position-command topics |

### 03 — Mobile manipulator

![Combined mobile base and mounted two-joint arm in the furnished Gazebo world and RViz](docs/images/mobile-manipulator.webp)

*Mobile manipulator — the integrated base and arm in Gazebo, alongside the complete RViz2 model and TF frames.*

The combined description reuses the mobile-base and arm-component Xacro files without introducing a second root frame. The arm mounts on the base using a fixed joint at `x = 0.25 m` and `z = base_height`.

The combined model also includes the mobile robot's RGB camera and uses the same differential-drive and arm joint-position controller definitions as the standalone models. A single Gazebo JointStatePublisher reports the two drive wheels and both arm joints on one stream. The dedicated bridge connects all four actuated joints, the camera, simulation clock and odometry TF to ROS 2.

The base accepts velocity commands and the two arm joints accept independent position targets. Coordinated task planning and autonomous navigation are future extensions. The combined model has been spawned and visualized successfully; full motion, sensor-stream and joint-feedback tests remain to be documented.

## System architecture

### Simulation data flow

```mermaid
flowchart LR
    X["URDF / Xacro"] --> RSP["robot_state_publisher"]
    X -->|expanded URDF parameter| SPAWN["ros_gz_sim create"]
    SPAWN --> GZ["Gazebo Sim"]
    RSP -->|robot_description / TF| RV["RViz2"]
    CMD["ROS 2 CLI / control nodes"] -->|commands| BR["ros_gz_bridge"]
    BR -->|velocity / joint targets| GZ
    GZ -->|joint states / TF / clock / camera| BR
    BR -->|joint states| RSP
    BR -->|camera / TF| RV
```

Each of the three simulation configurations uses its own bridge YAML. All share a common spawn launch file and use the original furnished test world by default. Each Gazebo launch expands its Xacro once and passes the same XML explicitly to robot_state_publisher and the Gazebo create node. Spawning does not depend on waiting for the robot_description topic; RViz still receives the description and TF from robot_state_publisher.

### Robot coordinate frames

The following is the **expected mobile-robot frame tree** from the geometry and drive-plugin configuration. The `odom` transform comes from simulation; remaining transforms follow the URDF.

```mermaid
flowchart TD
    O["odom"] --> F["base_footprint"]
    F --> B["base_link"]
    B --> L["left_wheel_link"]
    B --> R["right_wheel_link"]
    B --> M["middle_wheel_link"]
    B --> C["camera_link"]
    C --> CO["camera_link_optical"]
```

A recorded TF inspection from **17 December 2026** is preserved under [docs/tf](docs/tf/): [PDF report](docs/tf/frames_2026-12-17_21.02.55.pdf) · [Graphviz source](docs/tf/frames_2026-12-17_21.02.55.gv). This is a historical capture of an earlier mobile-base configuration, not a fresh test of the final camera or arm models.

## Repository structure

```text
ros2-robot-modeling-simulation/
├── README.md
├── .gitignore
├── scripts/
│   └── validate_models.py          # Expand and verify all model entry points
├── docs/
│   ├── images/                     # Original Gazebo and RViz2 screenshots
│   │   ├── mobile-robot.png
│   │   ├── robotic-arm.webp
│   │   └── mobile-manipulator.webp
│   └── tf/                         # Preserved TF inspection evidence
└── src/
    ├── my_robot_description/        # Robot modeling and visualization
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── launch/
    │   │   ├── display_model.launch.xml             # Shared visualization launch
    │   │   ├── display_mobile.launch.xml
    │   │   ├── display_arm.launch.xml
    │   │   ├── display_mobile_manipulator.launch.xml
    │   │   ├── display.launch.xml                   # Original compatibility launch
    │   │   ├── display2.launch.xml                  # Original compatibility launch
    │   │   └── display_manipulator.launch.xml       # Original compatibility launch
    │   ├── rviz/
    │   │   └── urdf_config.rviz
    │   └── urdf/
    │       ├── common_properties.xacro
    │       ├── mobile_base.xacro
    │       ├── mobile_base_gazebo.xacro
    │       ├── mobile_drive_gazebo.xacro            # Reusable differential-drive setup
    │       ├── camera.xacro
    │       ├── robotics_arm.xacro
    │       ├── arm_component.xacro
    │       ├── arm_gazebo.xacro
    │       ├── arm_control_gazebo.xacro             # Reusable arm position controllers
    │       ├── mobile_manipulator_gazebo.xacro      # Combined plugin integration
    │       ├── my_robot.urdf.xacro
    │       └── mobile_manipulator.xacro
    └── my_robot_bringup/            # Gazebo and ROS integration
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/
        │   ├── gazebo_bridge.yaml
        │   ├── arm_bridge.yaml
        │   └── mobile_manipulator_bridge.yaml
        ├── launch/
        │   ├── spawn_robot.launch.xml               # Shared simulation launch
        │   ├── my_robot_gazebo.launch.xml
        │   ├── arm_gazebo.launch.xml
        │   └── mobile_manipulator_gazebo.launch.xml
        └── worlds/
            ├── empty_world.sdf
            └── test_world.sdf
```

Generated `build/`, `install/`, and `log/` directories are excluded from version control and recreated locally by colcon.

## Installation

### Prerequisites

| Component | Target environment |
| --- | --- |
| Operating system | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco (desktop installation) |
| Simulation | Gazebo Harmonic and ros_gz |
| Visualization / description | RViz2, robot_state_publisher, joint_state_publisher_gui, Xacro |
| Build system | colcon, ament_cmake, rosdep |

Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) first. With ROS configured and rosdep initialized, install the workspace dependencies and build:

```bash
source /opt/ros/jazzy/setup.bash

sudo apt update
sudo apt install ros-jazzy-ros-gz python3-colcon-common-extensions python3-rosdep

git clone https://github.com/ABDULRAHMAN-ALSAADI/ros2-robot-modeling-simulation.git ros2_robot_ws
cd ros2_robot_ws

rosdep update
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install
source install/setup.bash
```

For every new terminal, source ROS 2 and the workspace overlay:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_robot_ws  # use the actual cloned workspace path
source install/setup.bash
```

## Running the models

Run one robot configuration at a time. Each Gazebo launch spawns **only** its selected model into the furnished `test_world.sdf` scene, using the same world layout. The examples below assume the workspace is built and sourced.

### RViz2 — inspect the URDF and joints

```bash
# Mobile robot and camera frames
ros2 launch my_robot_description display_mobile.launch.xml

# Standalone robotic arm
ros2 launch my_robot_description display_arm.launch.xml

# Combined mobile manipulator
ros2 launch my_robot_description display_mobile_manipulator.launch.xml
```

The named visualization launches start robot_state_publisher, joint_state_publisher_gui and RViz2 using an isolated topic prefix: `/mobile`, `/arm` or `/manipulator`. Robot descriptions, joint states and TF are isolated so that an RViz instance cannot accidentally pick up the other robot's description. The default RViz fixed frame is `base_footprint`. Use the GUI to move the non-fixed joints and inspect the TF display.

The original `display.launch.xml`, `display2.launch.xml` and `display_manipulator.launch.xml` remain available for course exercises on the standard global ROS topics. Run only one original display or Gazebo launch at a time to avoid conflicting publishers. Gazebo bringup continues to use standard global topics.

### Gazebo — differential-drive mobile robot

```bash
ros2 launch my_robot_bringup my_robot_gazebo.launch.xml
```

In another sourced terminal, send a low-speed motion command to the simulation:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.1}}"
```

Press Ctrl+C, then send a zero command to stop the simulated robot:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

Set the RViz fixed frame to `odom` to observe the base moving in the simulation reference frame. To inspect the camera stream, add an Image display in RViz2 and select `/image_raw`.

### Gazebo — standalone robotic arm

```bash
ros2 launch my_robot_bringup arm_gazebo.launch.xml
```

Send joint position targets within the modeled limits (radians):

```bash
ros2 topic pub --once /base_forearm_joint/cmd_pos std_msgs/msg/Float64 "{data: 0.75}"
ros2 topic pub --once /forearm_hand_joint/cmd_pos std_msgs/msg/Float64 "{data: 1.0}"
```

Inspect the resulting joint positions:

```bash
ros2 topic echo /joint_states --once
```

### Gazebo — combined mobile manipulator

```bash
ros2 launch my_robot_bringup mobile_manipulator_gazebo.launch.xml
```

In a second sourced terminal, test the arm and then the mobile base:

```bash
ros2 topic pub --once /base_forearm_joint/cmd_pos std_msgs/msg/Float64 "{data: 0.5}"
ros2 topic pub --once /forearm_hand_joint/cmd_pos std_msgs/msg/Float64 "{data: 0.8}"
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}"
```

After a brief motion test, stop publishing with Ctrl+C, and send a zero velocity command:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}"
ros2 topic echo /joint_states --once
```

The feedback should contain the two wheel joints and both arm joints. In RViz, use `odom` as the fixed frame to see the platform translate, and add an Image display on `/image_raw` for the RGB camera.

### Simulation worlds

All three launches default to the original furnished `test_world.sdf` (table, chair, walls and turtle models). The model positions, world physics and lighting are preserved. Its external [Gazebo Fuel](https://gazebosim.org/docs/harmonic/fuel_insert/) assets may require network access if not cached locally.

To test without those assets, pass the included self-contained world explicitly:

```bash
ros2 launch my_robot_bringup my_robot_gazebo.launch.xml \
  world:="$(ros2 pkg prefix --share my_robot_bringup)/worlds/empty_world.sdf"
```

The same `world:=` override works for the arm and combined manipulator. To use a locally saved copy of the original furnished scene, pass its absolute SDF path with the same option. Both bundled worlds are named `empty`; the launch and mobile-base bridge use this name.

## ROS 2 interfaces

| ROS topic | Message type | Direction | Model |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → Gazebo | Mobile robot, combined |
| `/base_forearm_joint/cmd_pos` | `std_msgs/msg/Float64` | ROS → Gazebo | Arm, combined |
| `/forearm_hand_joint/cmd_pos` | `std_msgs/msg/Float64` | ROS → Gazebo | Arm, combined |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo → ROS | All three |
| `/tf` | `tf2_msgs/msg/TFMessage` | Gazebo → ROS (mobile-base odom transform) | Mobile robot, combined |
| `/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo → ROS | Mobile robot, combined |
| `/image_raw` | `sensor_msgs/msg/Image` | Gazebo → ROS | Mobile robot, combined |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → ROS | All three |

The robot_state_publisher additionally produces the robot's link transforms on `/tf` and `/tf_static`. Simulation launch files enable simulated time for robot_state_publisher and RViz2.

## Validation and debugging

Useful commands when modifying the models:

From the workspace root with ROS 2 sourced, expand and verify all three Xacro models, joint connections, actuator plugin coverage, camera definitions and joint-state publisher configuration:

```bash
python3 scripts/validate_models.py
```

If the wrong robot appears in RViz, close old launch processes, rebuild and source the current workspace, then use the named display commands above. If Gazebo shows repeated 'Waiting messages on topic [robot_description]', check that you are not launching the original installed files. The updated Gazebo launch passes the URDF explicitly as a parameter. Use `ros2 pkg prefix my_robot_bringup` and `ros2 pkg prefix my_robot_description` to verify which workspace overlay ROS 2 resolves. For an isolated mobile visualization, inspect `/mobile/robot_description`, `/mobile/joint_states`, and TF with:

```bash
ros2 topic echo /mobile/robot_description --once --qos-durability transient_local
ros2 run tf2_tools view_frames --ros-args -r /tf:=/mobile/tf -r /tf_static:=/mobile/tf_static
```

The following commands use the standard global topics for the original display launches and Gazebo bringup:

```bash
# Expand and inspect the descriptions
xacro src/my_robot_description/urdf/my_robot.urdf.xacro > /tmp/mobile_robot.urdf
xacro src/my_robot_description/urdf/robotics_arm.xacro > /tmp/robotics_arm.urdf
xacro src/my_robot_description/urdf/mobile_manipulator.xacro > /tmp/mobile_manipulator.urdf

# Inspect ROS and Gazebo communication
ros2 topic list
ros2 topic info /joint_states -v
gz topic -l

# Inspect TF (while the relevant model is running)
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo odom base_footprint  # mobile simulation

# Inspect camera publishing frequency (mobile simulation)
ros2 topic hz /image_raw
```

Optionally install `liburdfdom-tools` to validate the expanded URDF with `check_urdf`, and `ros-jazzy-tf2-tools` if the TF inspection tool is missing.

### Current status and next steps

- [x] Modular robot descriptions, joint definitions and reusable inertia macros
- [x] RViz2 launch configurations for all three models
- [x] Separate Gazebo launch configurations and topic bridges for all three robot models
- [x] Shared furnished world, reusable base and arm simulation plugins, and unified combined joint feedback
- [x] Preserved historical TF documentation
- [x] Spawn and visualize all three models independently in the furnished world
- [x] Capture Gazebo and RViz2 screenshots for each model (25 December 2026)
- [ ] Record motion and sensor demonstrations for each applicable model
- [ ] Validate combined base motion, arm joints, camera and TF together in Gazebo
- [ ] Explore coordinated manipulation and navigation planning
- [ ] Explore ros2_control, Nav2, SLAM, and MoveIt 2 in follow-up work

The three screenshots above document successful spawning and RViz2 visualization in the furnished world on 25 December 2026; each shows an OK robot-model status and TF visualization. They demonstrate visual runtime integration, not a quantitative motion, sensor-stream, or controller-performance test. No physical-hardware or autonomous-navigation performance claims are made.

## Author and learning resources

**Abdulrahman Alsaadi** · Mechatronics Engineer | Robotics R&D

- [Engineering portfolio](https://abdulrahman-alsaadi.github.io/)
- [GitHub profile](https://github.com/ABDULRAHMAN-ALSAADI)

References: [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/), [Gazebo Harmonic documentation](https://gazebosim.org/docs/harmonic/), and Edouard Renard's ROS 2 Level 2 course.

This is an educational engineering repository. No explicit repository license has been selected yet.
