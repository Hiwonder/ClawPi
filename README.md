# ClawPi

English | [中文](README_cn.md)

## Product Overview

### About ClawPi

ClawPi is a ROS 2 mobile manipulation platform that combines a mobile base, robotic arm, perception, navigation, and voice interaction in one development workspace. We built this repository to help projects grow from a single sensor demo into a complete robot application: ClawPi can perceive its surroundings, follow paths, navigate mapped spaces, track targets, and coordinate arm actions.

Hardware drivers, controllers, calibration tools, simulation descriptions, application examples, SLAM, navigation, and large-model integrations are organized as ROS 2 packages so they can be composed and extended as the project grows.

### A Mobile Robot That Can Act on What It Sees

**Mobile manipulation**: The controller layer supports chassis motion and arm control, including mecanum-style planar motion, odometry, IMU filtering, servo control, and initial-pose handling.

**Perception**: Camera and LiDAR launch files are paired with OpenCV, MediaPipe, YOLO, hand tracking, gesture recognition, face tracking, line following, and object tracking examples.

**Mapping and navigation**: The stack includes SLAM, RTAB-Map, RViz configurations, Nav2 navigation, map saving, localization, and waypoint-oriented road-network workflows.

**Voice and intelligent interaction**: Offline microphone/ASR packages, voice-controlled movement and vision tasks, text-to-speech support, and large-model examples connect natural-language commands with robot actions.

### What You Can Build

- Chassis teleoperation, line following, object tracking, and self-driving behaviors
- Arm and body coordination, hand trajectory control, and gesture-based interaction
- Color detection, color tracking, color sorting, face tracking, and YOLO detection
- RGB-D processing, point clouds, shape recognition, depth measurement, and target grasping
- SLAM, map saving, Nav2 navigation, automatic transport, and road-network workflows
- Voice control and large-model applications for movement, vision, navigation, and task execution

## Architecture and Capabilities

### Hardware and ROS 2 Foundation

- ROS 2 Python packages with standard launch, configuration, and message interfaces
- URDF/Xacro robot description for RViz visualization and simulation-oriented development
- Hardware abstraction for the robot controller, servos, chassis, IMU, cameras, and LiDAR
- Configurable machine, camera, chassis, language, and microphone environments

### Perception, Control, and Navigation

- OpenCV, MediaPipe, and YOLO application nodes that publish robot control commands
- SLAM and localization workflows with RViz visualization
- Nav2 navigation with configurable maps, namespaces, and robot parameters
- Road-network construction, waypoint navigation, visualization, and operator UI

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Product Page**: [https://www.hiwonder.com/products/clawpi](https://www.hiwonder.com/products/clawpi)
- **Official Documentation**: [https://docs.hiwonder.com/projects/ClawPi/en/latest/](https://docs.hiwonder.com/projects/ClawPi/en/latest/)
- **Technical Support**: support@hiwonder.com

## Getting Started

### Prerequisites

- ClawPi robot and supported camera, LiDAR, and controller hardware
- Ubuntu with ROS 2 installed and sourced
- A configured ROS 2 workspace, typically `~/ros2_ws`
- Dependencies required by the selected perception, navigation, or large-model example

### Build the Workspace

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Set the machine profile before launching:

```bash
export need_compile=True
export MACHINE_TYPE=ClawPi
```

### Start the Robot Stack

```bash
ros2 launch bringup bringup.launch.py
```

For focused development:

```bash
ros2 launch peripherals teleop_key_control.launch.py
ros2 launch slam slam.launch.py enable_save:=false
ros2 launch navigation navigation.launch.py map:=map_01
ros2 launch example color_track_node.launch.py
```

Launch names and parameters are defined under `src/*/launch` and `src/*/config`. Hardware-dependent examples require the corresponding sensor or actuator to be connected and configured first.

## Repository Structure

```text
ClawPi/
├── src/
│   ├── driver/                  # Chassis, arm, servo, and controller interfaces
│   ├── peripherals/             # Camera, LiDAR, IMU, and teleoperation
│   ├── app/                     # Application perception and control nodes
│   ├── example/                 # Vision, manipulation, body, voice, and transport
│   ├── slam/                    # SLAM workflows and map utilities
│   ├── navigation/              # Nav2 navigation and RViz configurations
│   ├── road_network/            # Waypoint and road-network navigation
│   ├── large_models/             # Model, voice, and agent runtime interfaces
│   ├── large_models_examples/    # Large-model application examples
│   ├── calibration/             # Motion and sensor calibration
│   └── simulations/              # ClawPi URDF/Xacro and visualization assets
```

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com
- **Documentation**: Follow the official guides for hardware setup and robot calibration

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education