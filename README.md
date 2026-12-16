# EmbodiedOS

A Full-Stack Embodied Intelligence Development Platform for General-Purpose Mobile Manipulators

面向通用移动操作机器人的全栈具身智能开发平台。长期目标是打通建模、仿真、真实硬件、感知、导航、操作与智能决策，并用可重复的测试验证每一层。

当前为 **V0.1 · Task 02 四轮修订版**。EmbodiedBot 已通过本地模型、无图形启动和 RViz2 交互验收。模型包含四轮独立驱动、左右差速滑移转向的底盘、六轴机械臂、双指夹爪和 RGB-D、LiDAR、IMU 安装坐标。当前仅展示关节运动，尚未接入物理仿真、控制或传感器数据。后续任务见[路线图](docs/roadmap.md)。

```text
docs/          架构、开发指南、路线图
scripts/       环境检查、依赖解析、构建与测试
ros2_ws/src/
  embodied_description/  EmbodiedBot Xacro 模型、Launch 与 RViz2 配置
  embodied_core/        C++17 发布端
  embodied_tools/       Python 订阅端
  embodied_interfaces/  接口包注册
.github/workflows/      GitHub Actions
```

## 从仓库根目录开始

使用 Ubuntu 24.04 LTS（原生或 WSL2）、ROS 2 Jazzy、系统 Python 3.12、GCC/G++、CMake、colcon、ament、rosdep 和 Git。尚未安装基础工具时先看[环境配置](docs/development.md#环境配置)。图形展示使用 RViz2 和 joint_state_publisher_gui。CI 默认无图形运行。本阶段无需 Gazebo 或 ros2_control。

```bash
scripts/check_env.sh
scripts/setup_env.sh            # 仅核对依赖
# 如缺少软件包，显式执行 scripts/setup_env.sh --install
scripts/build.sh
scripts/test.sh
```

## 展示 EmbodiedBot

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch embodied_description display.launch.py
```

可分别拖动左前、右前、左后、右后四个轮轴滑块，观察轮毂标记和轮系 TF。六个机械臂关节也可独立拖动，左指滑块控制双指同步开合。详细参数、坐标约定和调试方法见[机器人建模指南](docs/robot_description.md)。

![EmbodiedBot 在 RViz2 中的实测画面](docs/embodied_bot_rviz.png)

无图形环境可用以下命令代替默认启动命令。

```bash
ros2 launch embodied_description display.launch.py use_rviz:=false use_gui:=false
```

## 运行心跳

每个新终端均先在仓库根目录执行以下两行。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
```

终端一启动发布端。默认每秒发送一条 `std_msgs/msg/UInt64`。

```bash
ros2 run embodied_core heartbeat_publisher
```

终端二启动订阅端。观察 `sequence` 和 `count` 递增，晚加入时二者可能不同。

```bash
ros2 run embodied_tools heartbeat_subscriber
```

终端三检查话题。用 Ctrl+C 停止持续运行的命令。

```bash
ros2 topic list
ros2 topic info /embodiedos/dev/heartbeat
ros2 topic echo /embodiedos/dev/heartbeat --once
ros2 topic hz /embodiedos/dev/heartbeat
```

停止原发布端，再用 `ros2 run embodied_core heartbeat_publisher --ros-args -p frequency_hz:=4.0` 试验 4 Hz。参数使用浮点数，启动后只读。

进一步阅读[架构与边界](docs/architecture.md)、[源码和调试指南](docs/development.md)、[开发规范](AGENTS.md)。
