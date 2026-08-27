# ClawPi

English | [中文](README_cn.md)

## Product Overview

### About ClawPi

ClawPi is an intelligent mobile robot product based on ROS 2, designed for autonomous movement, visual perception, and interactive robotics projects. It combines a mecanum-wheel chassis, camera, sensors, screen interaction, and optional expansion modules to create a complete learning and development platform for mobile robotics.

From chassis control and sensor feedback to visual tracking, line following, mapping, navigation, voice interaction, and mobile grasping, ClawPi provides a practical path for building robots that can move through and respond to their environment.

Whether you are a student, maker, educator, or robotics developer, ClawPi gives you a capable foundation for developing real mobile robot applications.

### The Core: A Mobile Robot Built for Real Environments

ClawPi is built around movement, perception, and autonomous behavior.

**Mecanum-Wheel Mobility**: The mecanum chassis supports omnidirectional movement for flexible indoor driving. ROS 2 examples cover keyboard control, gamepad control, velocity commands, chassis calibration, and movement-based applications.

**Multi-Sensor Perception**: Camera, IMU, encoder, line sensor, and LiDAR resources support environmental sensing and robot feedback. Users can combine visual and sensor data to develop responsive robot behaviors.

**Interactive Expansion**: The product supports screen display, voice interaction, and optional gripper applications, enabling richer projects that combine movement, perception, and physical interaction.

### The Software Stack: From Basic Movement to Autonomous Navigation

ClawPi includes a complete ROS 2 software ecosystem for mobile robot development.

**Vision Applications**: OpenCV, MediaPipe, and YOLO examples support color detection, color tracking, face tracking, hand tracking, body interaction, and general-object detection.

**Autonomous Navigation**: SLAM, localization, Nav2 navigation, waypoint tasks, and road-network applications provide a full workflow for mapping, planning, and autonomous movement.

**Intelligent Robot Tasks**: Voice-control examples, large-model applications, smart logistics, line-following transport, navigation transport, and OpenClaw-related projects help users explore intelligent mobile robotics.

### What You Can Build

**Robot Fundamentals** — Chassis driving, keyboard and gamepad control, controller communication, servo control, IMU use, linear and angular calibration, and LCD display interaction.

**Visual and Sensor Applications** — Color recognition and tracking, face tracking, hand tracking, body interaction, line following, YOLO detection, camera streaming, and sensor-driven robot behavior.

**Autonomous Robot Tasks** — SLAM mapping, localization, Nav2 navigation, waypoint movement, road-network navigation, visual patrol, smart logistics, line-following transport, voice-controlled movement, and mobile grasping applications.

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Product Page**: [https://www.hiwonder.com/products/clawpi](https://www.hiwonder.com/products/clawpi)
- **Official Documentation**: [https://docs.hiwonder.com/projects/ClawPi/en/latest/](https://docs.hiwonder.com/projects/ClawPi/en/latest/)
- **Technical Support**: support@hiwonder.com

## Getting Started

### Hardware Requirements

- ClawPi mobile robot and controller
- Camera, sensors, and accessories supplied with the selected product configuration
- A stable, open test area for chassis movement and navigation applications

### Software Setup

1. Follow the [official documentation](https://docs.hiwonder.com/projects/ClawPi/en/latest/) to complete product assembly, network configuration, and sensor calibration
2. Open the ROS 2 workspace on the ClawPi controller
3. Build and source the workspace

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

4. Launch the robot software stack

```bash
ros2 launch bringup bringup.launch.py
```

5. Start a focused application such as keyboard control, visual tracking, SLAM, or navigation

```bash
ros2 launch peripherals teleop_key_control.launch.py
ros2 launch example color_track_node.launch.py
ros2 launch slam slam.launch.py enable_save:=false
ros2 launch navigation navigation.launch.py
```

Refer to the [official documentation](https://docs.hiwonder.com/projects/ClawPi/en/latest/) for detailed setup instructions and application tutorials.

## Repository Structure

```
ClawPi/
├── src/
│   ├── driver/                  # Controller, chassis, servo control, and SDK
│   ├── peripherals/             # Camera, LiDAR, IMU, and remote-control support
│   ├── interfaces/              # Shared ROS 2 messages and services
│   ├── calibration/             # Chassis and sensor calibration tools
│   ├── example/                 # Vision, movement, interaction, and transport examples
│   ├── app/                     # Reusable application nodes
│   ├── slam/                    # SLAM and mapping applications
│   ├── navigation/              # Navigation configuration and launch files
│   ├── road_network/            # Waypoint and road-network navigation
│   ├── large_models/            # Voice and AI runtime support
│   ├── large_models_examples/   # Voice and large-model examples
│   ├── lcd_display_pkg/         # LCD display and camera forwarding
│   ├── bringup/                 # Robot startup and device checks
│   └── simulations/             # ClawPi robot model and visualization resources
└── README.md
```

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com
- **Documentation**: Comprehensive guides and tutorials

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education
