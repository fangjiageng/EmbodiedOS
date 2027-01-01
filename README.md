# EmbodiedOS

A Full-Stack Embodied Intelligence Development Platform for General-Purpose Mobile Manipulators

面向通用移动操作机器人的全栈具身智能开发平台。长期目标是打通建模、仿真、真实硬件、感知、导航、操作与智能决策，并用可重复的测试验证每一层。

当前为 **V0.2 · Task 15**。[视觉抓放](docs/visual_pick_and_place.md)通过 `/robot/pick_and_place` 接收目标类别与放置区。侧桌 Gazebo 仿真中，同一请求从三个起点完成抓取、试抬、搬运、撤离和视觉复查，独立物理评测 3/3 通过。范围限于固定侧视 RGB-D、单个轴对齐的 60 mm 红色方块和已知空托盘。

[构建](docs/development.md)后，从仓库根目录执行一次隔离仿真。默认使用空闲域 222。`--execute` 会显式启用并发送运动请求，去掉该选项仅布置并核对初始场景。不要与其他同域实例并行。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 scripts/visual_bench.py middle --execute
```

### Task 14 红色方块感知

[红色方块感知](docs/object_perception.md)从腕部 RGB-D 自动估计物体中心，并给出抓取与预抓取 TCP。独立前桌仿真 10/10 位置通过几何检查，中心三维 RMSE 0.589 mm。未检查机械臂可达性，无运动执行。

构建后，在仓库根目录对同色贴片、蓝块和红色方块的真实冻结帧运行以下命令。终端输出 JSON，图像写入 `data/runs/task14/demo/<frame_key>/overlay.png`。更换为 `pair` 文件夹可复现双目标拒绝。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run embodied_perception objects inspect data/examples/task14/mixed/*.npz --out data/runs/task14/demo
```

### Task 13 相机几何

[腕部 RGB-D 相机几何](docs/camera_geometry.md)将同帧像素与深度转换为 `arm_base_link` 下的可见表面点。Gazebo 18 个靶面中心全部通过验证，三维 RMSE 0.605 mm。仅核验仿真标称外参，未独立求解手眼参数。

构建后可直接查询仓库附带的真实冻结帧，不必启动 Gazebo。第三行中的坐标是原始图像列和行。附图、RViz、现场取帧和回放命令见[实验指南](docs/camera_geometry.md)。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run embodied_perception camera query data/examples/task13/observe/*.npz 320 260
```

### Task 12 物理抓放

[已知坐标下的物理抓放](docs/pick_and_place.md)使用实验室侧桌、双指接触反馈和真实动态方块。控制节点按阶段规划与执行，独立评测器检查方块是否完整落入托盘并静止。[Task 11](docs/planning_scene.md) 的原始实验室和 [Task 10](docs/moveit2.md) 空场仍可单独启动。

构建后在仓库根目录执行以下命令。第一条实验只预览，第二条显式启动一次隔离 Gazebo 运动。两条依次运行，各自创建新世界并在结束后退出。默认使用空闲 ROS 域 221 和随机 Gazebo 分区。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
/usr/bin/python3 scripts/pick_bench.py preview
/usr/bin/python3 scripts/pick_bench.py trial --execute
```

前置能力见[整机传感器与录制](docs/sensors.md)、[机器人应用接口](docs/robot_interfaces.md)、[控制指南](docs/control.md)、[监控实验](docs/monitoring.md)和[路线图](docs/roadmap.md)。

```text
docs/          架构、开发指南、路线图
scripts/       环境检查、依赖解析、构建与测试
ros2_ws/src/
  embodied_bringup/      整机启动、RViz 观测、限时录制与只读回放
  embodied_description/  EmbodiedBot Xacro 模型、Launch 与 RViz2 配置
  embodied_moveit_config/ SRDF、KDL、OMPL、仅规划的 move_group 与本地 FCL 检查
  embodied_control/      仿真硬件接口、控制器、诊断与运动演示
  embodied_simulation/   Gazebo 世界、实体生成、接触采样与传感器桥接
  embodied_core/        C++17 状态快照、关节校验、心跳和 TF 查询
  embodied_tools/       监控、受管执行、抓放阶段、客户端、TF 与运动学
  embodied_perception/  腕部 RGB-D 同步、表面点查询、方块定位与抓取候选
  embodied_interfaces/  RobotState、GetRobotStatus、ManageScene、MoveToPreset、SetGripperWidth、PlanArm、ExecutePlan
.github/workflows/      GitHub Actions
```

## 从仓库根目录开始

使用 Ubuntu 24.04 LTS（原生或 WSL2）、ROS 2 Jazzy、系统 Python 3.12、GCC/G++、CMake、colcon、ament、rosdep 和 Git。尚未安装基础工具时先看[环境配置](docs/development.md#环境配置)。图形展示使用 RViz2 和 joint_state_publisher_gui。CI 默认无图形运行。完整测试需要 Gazebo Harmonic、ros_gz、gz_ros2_control、ros2_controllers、MoveIt 2、OMPL 和 MoveIt RViz 插件，使用 Jazzy 软件源安装。

```bash
scripts/check_env.sh
scripts/setup_env.sh            # 仅核对依赖
# 如缺少软件包，显式执行 scripts/setup_env.sh --install
scripts/build.sh
scripts/test.sh
```

## 一条命令观察整机

构建成功后，在空闲的本地仿真域运行。下方其他启动示例是独立入口，切换前先退出当前实例。整机默认开启控制与传感器，运动许可关闭。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
ros2 launch embodied_bringup bringup.launch.py world:=indoor_room use_rviz:=true
```

等待 `sensors ready` 与控制器就绪，查看门洞、墙和桌腿。WSL2 下可以用 `resolution:=320x240` 降低图像负载。见[采集、四个实验与回放](docs/sensors.md)，内含本地示例包路径。下载源码后需要自己录制，bag 不随 Git 分发。

## 预览一条机械臂轨迹

独立启动，A、B 两个终端先各自执行上一节的环境设置（运行到 export GZ_PARTITION 为止），确认域和分区空闲。A 启动后等到监控正常。无图形时去掉 `use_rviz:=true`。省略 `use_moveit` 时不启动规划服务。

```bash
# A
ros2 launch embodied_bringup bringup.launch.py world:=empty_world use_sensors:=false use_moveit:=true use_rviz:=true
# B
ros2 run embodied_tools arm_state
ID=$(ros2 run embodied_tools arm_plan joint --angles 0 -0.55 0.82 0 -0.58 0)
ros2 run embodied_tools arm_plan inspect
```

以上步骤保持许可关闭。`ID` 只对应最近一次成功预览，默认有效 120 秒。WSL 下建议 B 用 `ros2 run embodied_tools arm_plan session` 在同一会话内操作，减少新节点发现。见[位姿目标、显式执行与中途停止](docs/moveit2.md#按终端操作)。

## 查看机械臂 TCP

沿用上面的环境，先退出其他实例，确认本机域和分区空闲。终端 A 启动空场，终端 B 加载相同环境后执行只读查询。启动时许可关闭。

```bash
# A
ros2 launch embodied_bringup bringup.launch.py world:=empty_world arm_lab:=true use_rviz:=true
# B
ros2 run embodied_tools arm_state --watch
```

[四个实验与实测数据](docs/arm_kinematics.md)包括工作台观察、显式启用、开合、取消、禁用与退出。当前范围为正运动学和空载预设，尚未实现任意位姿规划或抓放。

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

## 在空场主动控制

关闭其他仿真实例，使用两个终端，均在仓库根目录执行。仅连接本机仿真，默认使用非零 ROS 域 97 和独立 Gazebo 分区。终端一启动，追加 `gui:=false` 可关闭图形。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=true
```

等控制器激活且仿真运行后，在终端二检查并演示。组合动作会收臂、短途前行、确认停车、展开机械臂、开合夹爪并收臂。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run embodied_control control_check
ros2 run embodied_control control_demo --ros-args -p scenario:=combined
```

演示结束后可用 `ros2 run embodied_control keyboard`，W/S 前后，A/D 左右，空格请求停车，Q 退出。先停客户端再 Ctrl+C 关闭仿真。独立演示、CLI 同域设置、重启与实测边界见[控制指南](docs/control.md)。

## 只读监控

先用上面的命令启动受控空场。保持仿真运行，在新终端从仓库根目录执行以下命令。每个终端都需要加载本项目工作空间。若包找不到，先用 `ros2 pkg prefix embodied_tools` 检查当前环境。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch embodied_tools monitoring.launch.py mode:=controlled use_sim_time:=true
```

观察终端需要与仿真处于同一 ROS 域。以下是受控模式默认值，自定义域时三端同步调整。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once \
  --filter "any(s.name=='embodiedos/system' for s in m.status)"
```

仿真运行、服务和 TF 就绪且连续取得三组新证据后，`embodiedos/system` 显示 `ok`。暂停时诊断仍持续输出。监控不会发运动指令或自动停车。被动模式、故障注入、退出和时间语义见[监控指南](docs/monitoring.md)。

## 机器人应用接口

沿用上面的受控空场和只读监控，先结束键盘与自动演示。以下两个新终端均在仓库根目录加载同一环境。默认只允许本机隔离仿真，域号与分区应与已有实例一致。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
```

终端 C 只启动应用层。启动后许可关闭。

```bash
ros2 launch embodied_tools robot_api.launch.py
```

终端 D 读取状态并查看一次快照。

```bash
ros2 topic echo /robot/state --once
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
```

仅在自己的空场且没有其他操控端时，等 `reason=DISABLED` 后按需逐条执行。最后一条命令撤销本应用的预设许可。原生控制器入口不受它约束。

```bash
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools preset_client ready --cancel-after 0.9
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
```

观察 `stop_confirmed` 并确认反馈稳定，再依次退出应用、监控和仿真。详见[四个实验与故障恢复](docs/robot_interfaces.md)。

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
