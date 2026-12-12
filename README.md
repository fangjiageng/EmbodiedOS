# EmbodiedOS

A Full-Stack Embodied Intelligence Development Platform for General-Purpose Mobile Manipulators

面向通用移动操作机器人的全栈具身智能开发平台。长期目标是打通建模、仿真、真实硬件、感知、导航、操作与智能决策，并用可重复的测试验证每一层。

当前为 **V0.1 · Task 01**。已实现独立工作区、三个 ROS 2 包和开发心跳示例。心跳仅验证通信基础设施。后续任务见[路线图](docs/roadmap.md)。

```text
docs/          架构、开发指南、路线图
scripts/       环境检查、依赖解析、构建与测试
ros2_ws/src/
  embodied_core/        C++17 发布端
  embodied_tools/       Python 订阅端
  embodied_interfaces/  接口包注册
.github/workflows/      GitHub Actions
```

## 从仓库根目录开始

使用 Ubuntu 24.04 LTS（原生或 WSL2）、ROS 2 Jazzy、系统 Python 3.12、GCC/G++、CMake、colcon、ament、rosdep 和 Git。尚未安装基础工具时先看[环境配置](docs/development.md#环境配置)。本阶段无需 Gazebo Harmonic、RViz2 或 ros2_control。

```bash
scripts/check_env.sh
scripts/setup_env.sh            # 仅核对依赖
# 如缺少软件包，显式执行 scripts/setup_env.sh --install
scripts/build.sh
scripts/test.sh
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
