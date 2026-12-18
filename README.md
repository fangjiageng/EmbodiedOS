# EmbodiedOS

A Full-Stack Embodied Intelligence Development Platform for General-Purpose Mobile Manipulators

面向通用移动操作机器人的全栈具身智能开发平台。长期目标是打通建模、仿真、真实硬件、感知、导航、操作与智能决策，并用可重复的测试验证每一层。

当前为 **V0.1 · Task 04**。四轮差速滑移 EmbodiedBot 已接入 Gazebo Harmonic，可在三个世界中观察自由落地、机械臂下摆、轮地接触和关节反馈。主动控制与传感器数据流的安排见[路线图](docs/roadmap.md)。

```text
docs/          架构、开发指南、路线图
scripts/       环境检查、依赖解析、构建与测试
ros2_ws/src/
  embodied_description/  EmbodiedBot Xacro 模型、Launch 与 RViz2 配置
  embodied_simulation/   Gazebo 世界、实体生成、时钟与关节桥接
  embodied_core/        C++17 心跳发布端和 TF 查询器
  embodied_tools/       Python 心跳订阅端、TF 查询和点转换
  embodied_interfaces/  接口包注册
.github/workflows/      GitHub Actions
```

## 从仓库根目录开始

使用 Ubuntu 24.04 LTS（原生或 WSL2）、ROS 2 Jazzy、系统 Python 3.12、GCC/G++、CMake、colcon、ament、rosdep 和 Git。尚未安装基础工具时先看[环境配置](docs/development.md#环境配置)。图形展示使用 RViz2 和 joint_state_publisher_gui。CI 默认无图形运行。完整测试需要 Gazebo Harmonic 和 ros_gz，使用 Jazzy 软件源安装。

```bash
scripts/check_env.sh
scripts/setup_env.sh            # 仅核对依赖
# 如缺少软件包，显式执行 scripts/setup_env.sh --install
scripts/build.sh
scripts/test.sh
```

## 在 Gazebo 中观察被动运动

以下三个启动命令任选一个。用 Ctrl+C 退出，等待命令返回后再切换场景或启动展示、TF 演示。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch embodied_simulation simulation.launch.py world:=empty_world
ros2 launch embodied_simulation simulation.launch.py world:=indoor_room gui:=false
ros2 launch embodied_simulation simulation.launch.py world:=manipulation_lab paused:=true
```

操作台场景可点击左下角播放键，观察机械臂下摆和两个物体落到桌面。暂停、重置、无图形验收及 DART 夹爪约束限制见[仿真指南](docs/simulation.md)。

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

## 查询 TF2 和转换三维点

结束上一个展示实例，每个新终端先加载上面的两层环境。终端一启动演示，默认含 Python 查询器、点转换和仅供测试的固定 `odom`。无图形时附加 `use_rviz:=false use_gui:=false`。

```bash
ros2 launch embodied_description tf_demo.launch.py
```

终端二任选一个查询，用 Ctrl+C 结束。输出表示源系在目标系中的位姿。Python 示例另起节点名，避免与演示内的查询器重名。

```bash
ros2 run embodied_tools tf_inspector --ros-args -r __node:=camera_query \
  -p target_frame:=base_link -p source_frame:=camera_optical_frame
ros2 run embodied_core tf_inspector_cpp --ros-args \
  -p target_frame:=base_link -p source_frame:=tool0
```

在终端二运行 `ros2 topic echo /embodiedos/dev/transformed_point --once`，再从终端三发一个光学系测试点。

```bash
ros2 topic pub --once /embodiedos/dev/input_point geometry_msgs/msg/PointStamped \
  "{header: {frame_id: camera_optical_frame}, point: {x: 0.10, y: 0.05, z: 0.80}}"
```

预期在 `base_link` 中得到 `(1.08, −0.10, −0.024)` m。此例零时间戳请求最新变换，路径全为静态边。更多示例与时间规则见 [TF2 坐标系指南](docs/coordinate_system.md)。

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
