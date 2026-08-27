# ClawPi

[English](README.md) | 中文

## 产品概览

### 关于 ClawPi

ClawPi 是一套基于 ROS 2 的移动操作机器人软件平台，将移动底盘、机械臂、环境感知、建图导航和语音交互组合在同一个开发工作空间中。我们希望通过这套工程，让机器人项目从单个传感器示例自然走向完整应用：机器人可以感知环境、跟随路径、在地图中导航、追踪目标，并协调机械臂完成动作。

硬件驱动、控制器、标定工具、仿真描述、应用示例、SLAM、导航和大模型集成都以 ROS 2 软件包组织，便于在项目成长过程中按需组合和扩展。

### 让移动机器人根据视觉结果采取行动

**移动操作能力**：控制层支持底盘运动与机械臂控制，包含麦克纳姆底盘平面运动、里程计、IMU 滤波、舵机控制和初始位姿处理。

**环境感知**：仓库提供摄像头和 LiDAR 启动文件，并包含 OpenCV、MediaPipe、YOLO、手部跟踪、手势识别、人脸跟踪、巡线和目标跟踪示例。

**建图与导航**：软件栈包含 SLAM、RTAB-Map、RViz 配置、Nav2 导航、地图保存、定位，以及面向航点任务的路网导航流程。

**语音与智能交互**：离线麦克风/语音识别、语音控制移动和视觉任务、语音合成，以及将自然语言指令连接到机器人动作的大模型示例均已纳入工程。

### 你可以构建什么

- 底盘遥控、巡线、目标跟踪和自动驾驶行为
- 机械臂与身体协同、手部轨迹控制和手势交互
- 颜色检测、颜色跟踪、颜色分拣、人脸跟踪和 YOLO 检测
- RGB-D 处理、点云、形状识别、深度测量和目标抓取
- SLAM、地图保存、Nav2 导航、自动运输和路网导航
- 语音控制，以及用于移动、视觉、导航和任务执行的大模型应用

## 架构与能力

### 硬件与 ROS 2 基础

- 使用标准 launch、配置和消息接口组织的 ROS 2 Python 软件包
- 基于 URDF/Xacro 的机器人描述，支持 RViz 可视化和面向仿真的开发
- 面向控制板、舵机、底盘、IMU、摄像头和 LiDAR 的硬件抽象
- 支持配置机器类型、摄像头、底盘、语言和麦克风环境

### 感知、控制与导航

- 基于 OpenCV、MediaPipe 和 YOLO 的应用节点，可将感知结果发布为机器人控制指令
- 带 RViz 可视化的 SLAM 和定位流程
- 支持地图、命名空间和机器人参数配置的 Nav2 导航
- 路网构建、航点导航、可视化和操作界面

## 官方资源

### 幻尔科技官方

- **官方网站**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **产品页面**: [https://www.hiwonder.com/products/clawpi](https://www.hiwonder.com/products/clawpi)
- **官方文档**: [https://docs.hiwonder.com/projects/ClawPi/en/latest/](https://docs.hiwonder.com/projects/ClawPi/en/latest/)
- **技术支持**: support@hiwonder.com

## 快速开始

### 环境准备

- ClawPi 机器人及配套摄像头、LiDAR 和控制器硬件
- 已安装并完成环境配置的 Ubuntu 与 ROS 2
- ROS 2 工作空间，默认示例路径为 `~/ros2_ws`
- 根据所选感知、导航或大模型示例安装相应依赖

### 编译工作空间

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

启动前设置机器配置：

```bash
export need_compile=True
export MACHINE_TYPE=ClawPi
```

### 启动机器人软件栈

```bash
ros2 launch bringup bringup.launch.py
```

进行针对性开发时，可以只启动需要的功能：

```bash
ros2 launch peripherals teleop_key_control.launch.py
ros2 launch slam slam.launch.py enable_save:=false
ros2 launch navigation navigation.launch.py map:=map_01
ros2 launch example color_track_node.launch.py
```

具体启动名称和参数以 `src/*/launch` 与 `src/*/config` 中的文件为准。依赖硬件的示例需要先连接并完成对应传感器或执行器的配置。

## 仓库结构

```text
ClawPi/
├── src/
│   ├── driver/                  # 底盘、机械臂、舵机和控制器接口
│   ├── peripherals/             # 摄像头、LiDAR、IMU 和遥控
│   ├── app/                     # 应用层感知与控制节点
│   ├── example/                 # 视觉、操作、身体、语音和运输示例
│   ├── slam/                    # SLAM 流程和地图工具
│   ├── navigation/              # Nav2 导航和 RViz 配置
│   ├── road_network/            # 航点与路网导航
│   ├── large_models/             # 模型、语音和智能体运行接口
│   ├── large_models_examples/    # 大模型应用示例
│   ├── calibration/             # 运动和传感器标定
│   └── simulations/              # ClawPi URDF/Xacro 与可视化资源
```

## 社区与支持

- **GitHub Issues**：提交问题反馈和功能建议
- **邮件支持**：support@hiwonder.com
- **文档资料**：通过官方文档完成硬件配置和机器人标定

## 许可证

本项目开源，可用于教育和研究目的。

---

**幻尔科技** - 赋能机器人教育创新