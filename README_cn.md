# ClawPi

[English](README.md) | 中文

## 产品概述

### 关于 ClawPi

ClawPi 是一款基于 ROS 2 的智能移动机器人产品，面向自主移动、视觉感知和交互式机器人项目开发。产品将麦克纳姆轮底盘、相机、传感器、屏幕交互和可选拓展模块整合在一起，构建完整的移动机器人学习与开发平台。

从底盘控制和传感器反馈，到视觉跟踪、巡线、建图、导航、语音交互和移动抓取，ClawPi 为用户提供了一条构建环境感知与自主移动机器人的实践路径。

无论是学生、创客、教育工作者还是机器人开发者，都可以使用 ClawPi 开发真实的移动机器人应用。

### 核心能力：面向真实环境的移动机器人

ClawPi 围绕移动、感知和自主行为打造。

**麦克纳姆轮移动能力**：麦克纳姆轮底盘支持全向移动，适用于灵活的室内行驶。ROS 2 示例覆盖键盘控制、手柄控制、速度指令、底盘标定和移动应用。

**多传感器感知**：相机、IMU、编码器、巡线传感器和激光雷达相关资源支持环境感知和机器人反馈。用户可结合视觉与传感器数据开发响应式机器人行为。

**交互与拓展能力**：产品支持屏幕显示、语音交互和可选机械夹爪应用，使移动、感知与物理交互能够组合为更丰富的机器人项目。

### 软件生态：从基础移动到自主导航

ClawPi 提供完整的 ROS 2 移动机器人开发软件生态。

**视觉应用**：OpenCV、MediaPipe 和 YOLO 示例支持颜色检测、颜色跟踪、人脸跟踪、手部跟踪、人体交互和通用目标检测。

**自主导航**：SLAM、定位、Nav2 导航、航点任务和路网应用，提供建图、规划和自主移动的完整流程。

**智能机器人任务**：语音控制示例、大模型应用、智能物流、巡线运输、导航搬运和 OpenClaw 相关项目，帮助用户探索智能移动机器人应用。

### 你可以构建什么

**机器人基础** —— 底盘行驶、键盘和手柄控制、控制器通信、舵机控制、IMU 使用、线速度与角速度标定，以及 LCD 屏幕交互。

**视觉与传感器应用** —— 颜色识别与跟踪、人脸跟踪、手部跟踪、人体交互、巡线、YOLO 检测、相机图像传输和传感器驱动的机器人行为。

**自主机器人任务** —— SLAM 建图、定位、Nav2 导航、航点移动、路网导航、视觉巡逻、智能物流、巡线运输、语音控制移动和移动抓取应用。

## 官方资源

### 幻尔科技官方

- **官方网站**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **产品页面**: [https://www.hiwonder.com/products/clawpi](https://www.hiwonder.com/products/clawpi)
- **官方文档**: [https://docs.hiwonder.com/projects/ClawPi/en/latest/](https://docs.hiwonder.com/projects/ClawPi/en/latest/)
- **技术支持**: support@hiwonder.com

## 快速开始

### 硬件准备

- ClawPi 移动机器人和控制器
- 所选产品配置配套的相机、传感器和配件
- 用于底盘移动和导航应用的稳定、开阔测试区域

### 软件环境搭建

1. 按照[官方文档](https://docs.hiwonder.com/projects/ClawPi/en/latest/)完成产品组装、网络配置和传感器标定
2. 在 ClawPi 主控软件中打开 ROS 2 工作空间
3. 编译并加载工作空间

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

4. 启动机器人软件栈

```bash
ros2 launch bringup bringup.launch.py
```

5. 启动键盘控制、视觉跟踪、SLAM 或导航等具体应用

```bash
ros2 launch peripherals teleop_key_control.launch.py
ros2 launch example color_track_node.launch.py
ros2 launch slam slam.launch.py enable_save:=false
ros2 launch navigation navigation.launch.py
```

详细搭建步骤和应用教程请参考[官方文档](https://docs.hiwonder.com/projects/ClawPi/en/latest/)。

## 仓库结构

```
ClawPi/
├── src/
│   ├── driver/                  # 控制器、底盘、舵机控制和 SDK
│   ├── peripherals/             # 相机、激光雷达、IMU 和遥控支持
│   ├── interfaces/              # 共享 ROS 2 消息和服务
│   ├── calibration/             # 底盘和传感器标定工具
│   ├── example/                 # 视觉、运动、交互和搬运示例
│   ├── app/                     # 可复用应用节点
│   ├── slam/                    # SLAM 和建图应用
│   ├── navigation/              # 导航配置和启动文件
│   ├── road_network/            # 航点和路网导航
│   ├── large_models/            # 语音和 AI 运行支持
│   ├── large_models_examples/   # 语音和大模型示例
│   ├── lcd_display_pkg/         # LCD 显示和相机图像转发
│   ├── bringup/                 # 机器人启动和设备检查
│   └── simulations/             # ClawPi 机器人模型和可视化资源
└── README.md
```

## 社区与支持

- **GitHub Issues**: 提交问题反馈和功能建议
- **邮件支持**: support@hiwonder.com
- **文档资料**: 完整的教程指南

## 许可证

本项目开源，可用于教育和研究目的。

---

**幻尔科技** - 赋能机器人教育创新
