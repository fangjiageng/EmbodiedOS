# Task 06 · 给 EmbodiedBot 接上只读监控

先问两个问题。机器人当前在动吗？支持这个判断的数据还在更新吗？车速为零且里程计持续刷新，代表轮式反馈显示静止。里程计断流后，即使上一帧车速为零，也只能说当前运动状态未知。

监控只在隔离仿真中使用。它不会发速度、下轨迹、切控制器、重启进程或自动停车。`OK` 仅表示所选模式下的输入满足本页约定，不能当作运动许可。

整机入口自动启用[传感器检查](sensors.md)。启用时汇总节点订阅 `/embodiedos/monitoring/sensors`，将其附在 `/diagnostics` 中。传感器状态与 Task 07 所用的 `embodiedos/system` 独立。单独启动本页监控时默认关闭这一扩展。

## 1. 从新终端启动

Ubuntu 24.04、ROS 2 Jazzy、系统 Python 和 Gazebo Harmonic 的安装见[开发指南](development.md)及[控制指南](control.md)。首次配置在仓库根目录运行，缺依赖时使用 `scripts/setup_env.sh --install`。

```bash
scripts/setup_env.sh
scripts/build.sh
```

**每一个终端**都先回到仓库根目录，运行以下几行。命令只影响所在终端。选择一个没有其他实例的非零域。这里沿用 Task 05 的默认域 97。修改时几个终端一起改。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=97
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
ros2 pkg prefix embodied_core
ros2 pkg prefix embodied_tools
```

**终端 A** 启动已有受控空场。等 `embodied_bot ready, initial=True` 且时间推进。去掉 `gui:=false` 可以同时看 Gazebo。

```bash
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=true gui:=false
```

**终端 B** 只启动观察者。先出现等待信息，发现控制器、TF 和传感数据后开始计数。累计三组新证据后可看到 `监控正常 ok`。

```bash
ros2 launch embodied_tools monitoring.launch.py mode:=controlled use_sim_time:=true
```

**终端 C** 查看节点、输入和输出。控制器管理器也使用 /diagnostics，下面的过滤条件只选项目汇总数组。观察变化时去掉 `--once`，Ctrl+C 停止观察。

```bash
ros2 node list
ros2 node info /robot_state_monitor
ros2 node info /system_health_monitor
ros2 param list /system_health_monitor
ros2 param get /robot_state_monitor max_skew_s
ros2 topic info /joint_states --verbose
ros2 topic info /diagnostics --verbose
ros2 topic echo /embodiedos/monitoring/components --once
ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once \
  --filter "any(s.name=='embodiedos/system' for s in m.status)"
```

**终端 D** 按第 5 节选择演示。不要在启动客户端前额外订阅 /cmd_vel，Task 05 客户端会检查连接。结束时先停操作客户端和实验转发器，再用 Ctrl+C 分别关闭观察工具、监控和仿真。只有 B 是监控入口，单独启动不会生成机器人。

### 换用被动模式

关闭原实例后，终端 A、B 分别执行以下两条命令。A 的 `use_control` 默认为 false。被动 Launch 不自动选择域，务必先加载前面的环境。

```bash
# A
ros2 launch embodied_simulation simulation.launch.py world:=empty_world gui:=false
# B
ros2 launch embodied_tools monitoring.launch.py mode:=passive
```

若 A 追加 `bridge_joint_states:=false`，B 也要追加相同参数。监控无法从“没收到消息”推断操作者是否主动关桥。关桥时 wheels、arm、gripper 明示 disabled，仍检查时钟、静态相机 TF 和 C++ 进程。被动模式下 base、snapshot 和 controllers 为 not_applicable。受控模式始终要求关节、里程计、四个控制器和动态 TF。只在普通展示中使用 Task 03 的临时 odom，不与监控实验混跑。

## 2. 一条消息如何到达诊断终端

```mermaid
flowchart LR
    subgraph A[终端 A · 仿真]
      G[Gazebo] --> JS[joint_state_broadcaster]
      G --> BC[base_controller]
      G --> CLK[clock_bridge]
      G --> CM[controller_manager]
      JS -->|/joint_states| RSP[robot_state_publisher]
    end
    subgraph B[终端 B · 只读监控]
      C[robot_state_monitor · C++]
      H[system_health_monitor · Python]
      C -->|/embodiedos/monitoring/components| H
    end
    JS -->|/joint_states| C
    BC -->|/odom| C
    RSP -->|/robot_description| C
    CLK -->|/clock| C
    CLK -->|/clock| H
    BC -->|/tf| H
    RSP -->|/tf 和 /tf_static| H
    H -.->|异步只读 ListControllers| CM
    CM -->|原生诊断| D["/diagnostics"]
    H -->|embodiedos 前缀| D
    D --> T[终端 C · topic echo]
    C -->|组件摘要| T
```

图中的 JS 是受控模式的发布者。被动模式换成 joint_bridge。终端 D 的键盘和演示继续走已有控制链路。

### 从 JointState 读出两个关节

在本机空场抓到的一帧 `sensor_msgs/msg/JointState` 的时间为 10.549 s，frame_id 为 base_link。`arm_joint_2` 在名称数组的第 2 项，`front_left_wheel_joint` 在第 7 项。两者都报告位置和速度，effort 的 12 个槽位都是 NaN。本例的序号只描述这次抓包。

1. [C++ 节点](../ros2_ws/src/embodied_core/src/robot_state_monitor.cpp)先从持久化的 /robot_description 解析 URDF。当前模型中 continuous 对应四轮、revolute 对应六轴、prismatic 对应双指。右指带 mimic，不计入主动驱动器必需数。加载前显示 waiting_urdf，解析失败显示 invalid_urdf。
2. [关节检查器](../ros2_ws/src/embodied_core/src/state_checks.cpp)先检查名称、重复项和数组长度，再执行 `auto & a = axes.at(msg.name[i]);`。即使调换轮轴和肩关节的顺序，位置仍能对应到正确关节。结构错误会拒绝整帧，某一位置非法则仅拒绝该轴，其他合法轴仍可更新。
3. 左前轮位置用 rad，可多圈累计，速度用 rad/s。肩关节位置用 rad，和本次 URDF 的上下限比较。主动指位移用 m。每个独立关节都保存自己的源时间和最后有效接收时刻。可选字段空缺或非有限时标记 unavailable。分批只发轮子时，肩关节时间不会跟着更新。
4. 每 0.2 单调秒复制一次 `const Snapshot snap = state_;`。wheels 输出各轮速度及最大绝对轮速，arm 输出各轴位置，gripper 输出主动位移和可选的从动读数。比较 required/fresh、missing、stale、invalid、last_valid_s、age_s 和最大越限量即可定位问题。
5. [Python 汇总](../ros2_ws/src/embodied_tools/embodied_tools/system_health_monitor.py)按 status.name 分别记时。即使还在收到 wheels，arm 超过 2 单调秒没出现仍会单独报告 component_missing。整个 Python 进程退出只能由外部观察者发现。

一句话理解，一条消息里的数组下标只对这一帧有意义，跨帧跟踪使用关节名和各自的时间。

### 两路输入与 TF

/odom 的 pose 在 odom 系表达，twist 在 base_footprint 系表达。检查帧名、三维位置、线速度、角速度、四元数各分量及模长，模长误差最多 0.01。只在新鲜合法时按 |linear.x| > 0.01 m/s 或 |angular.z| > 0.02 rad/s 标记 moving，其他有效样本显示 stationary。阈值用于滤除静止微小噪声，无法证明轮地无滑移。

`snapshot.skew_s` 是各必需轴源时刻与里程计时刻偏差的最大绝对值。两源各自新鲜仍可能相差 0.20 s，默认会得到 unsynced。各路独立结果保留，跨源组合降级。这个快照没有做硬同步或插值。

TF2 查询 base_footprint 到 camera_optical_frame、tool0、四个轮系和 odom 到 base_footprint。相机固装在底盘上，静态安装关系的时间可为零。动态查询用 `lookup_transform(target, source, Time())` 取最新公共时刻，再检查时间差。能查到旧变换不代表当前输入正常，相关关节和里程计另行判定。TF 中的右指可以由 mimic 推导，只有关节消息确实提供右指时才记录其反馈，物理开口另见[双指实测](control.md)。

## 3. ROS 2 概念与可观察效果

| 背景和变量 | 代码或命令 | 现象与直观理解 |
| --- | --- | --- |
| Node 给每个运行实例命名 | `Node("robot_state_monitor")`、`ros2 node list` | 监控入口只创建两个节点，单独停掉 C++ 后 Python 仍能运行。 |
| Publisher 写 Topic，Subscriber 接收它 | `create_publisher<Array>`、`create_subscription<Joints>`，观察 /joint_states 和 components | 每秒约 100 帧关节反馈变成约 5 份诊断，发布和使用数据的两方可独立启动。 |
| Timer 负责输入沉默时的判断 | `create_wall_timer` 和 `create_timer(..., clock=self.steady)` | 即使 /odom 不再触发回调，下一次检查仍会报告过期。 |
| QoS 决定是否能匹配、保留哪些样本 | `ros2 topic info /joint_states --verbose` | 先查发布和订阅端的兼容性，再判断是否断流。 |
| Parameter 调节判定边界 | `ros2 param set /robot_state_monitor max_skew_s 0.2` | 下次检查读取新值。改回 0.1，观察原有阈值恢复。 |
| Executor 调度已就绪的回调 | C++ `rclcpp::spin`，Python `rclpy.spin_once` | 两个进程各有单线程执行器。单次回调越短，其他输入越快得到处理。 |
| Callback Group 限制哪些回调可并发 | 普通订阅、参数、Timer 和服务客户端用各节点默认互斥组，TF Listener 用其自带可重入组 | 当前单线程按次序处理，组本身不会新建线程。共享快照无需跨线程锁。 |
| Service Client 等待控制器列表 | `service_is_ready()`、`call_async()`、`future.done()` | 每 50 ms 单调时间检查一次请求进度，最多一个有效请求。没有嵌套 spin，慢响应不会卡住汇总。 |
| Launch 负责装配 | `ros2 launch embodied_tools monitoring.launch.py --show-args` | 选择模式、监控进程和重映射。Launch 不创建机器人或控制器。 |

### 时间与恢复

| 量 | 所用时钟 | 回答的问题 |
| --- | --- | --- |
| header.stamp、last_valid_s、raw_stamp_s | 消息源时间，默认仿真秒 | 这一帧是什么时候采到的？最后接受的是哪一帧？ |
| age_s、skew_s、各动态 TF 的 age_s | 同一 ROS 时间域内相减 | 数据有多旧？两路样本是否接近？ |
| since_rx_wall_s、since_valid_wall_s、age_wall_s | 各进程内部单调秒 | 实际有多久没有收包、通过校验或取得服务结果？ |

启动预热期允许 DDS 发现和第一次查询。未收到时钟、初始时间为零、持续收到同一时间分别对应 clock_missing、clock_zero、clock_not_advancing。仿真暂停时钟可能停发，也可能继续发布相同值。只有操作者确认世界控制请求或另有世界状态证据时才认定暂停，监控不会推断 Gazebo 崩溃。

若时钟前进但源时间重复，包接收时间仍会变化，最后有效时间不变，过期后报告 stamp_stuck。未来、过旧和逆序数据不得刷新有效期。回退时清空旧快照、组件、未完成请求、动态 TF 与恢复证据，保留静态安装关系。接收新周期数据前拒绝明显来自旧周期的未来样本。标准消息没有世界代号，若迟到数据恰好与新周期时间窗重叠，仅凭时间戳不能完全区分。

诊断级别按 **ERROR → STALE → WARN → OK** 排序，保留各项故障并列出原因。一个组件的失联不能覆盖另一个明确错误。每次有效恢复都需新证据，包含新的必需轴时间、里程计时间、动态 TF、时钟和控制器应答。低频服务两次更新之间保持已有判断。服务查询区分 service_unavailable、waiting、timeout、result_stale、missing、inactive，超时后移除本地挂起请求，晚到结果没有写回路径。恢复栏 recovery 达到阈值才给出 OK。

```mermaid
sequenceDiagram
    participant O as 真实 /odom 转发器
    participant C as C++ 组件
    participant H as Python 汇总
    participant T as 终端 C
    O->>C: 有效里程计
    C->>H: 新鲜的 base
    H->>T: OK
    Note over O,C: 仅停止实验转发，原仿真继续
    C->>C: 每 0.2 单调秒检查源年龄
    C->>H: base stale，snapshot incomplete
    H->>T: STALE，其他组件继续
    O->>C: 重新转发真实新帧
    C->>H: base ok
    H->>T: WARN recovering
    H->>H: 等待三组不同证据
    H->>T: OK
```

## 4. 参数、接口和 QoS

配置集中在 [monitoring.yaml](../ros2_ws/src/embodied_tools/config/monitoring.yaml)。下表是监控 Launch 的默认值。`use_sim_time` 通过 Launch 传递给两个节点，直接 ros2 run 单节点时要自行传入参数文件或 `-p use_sim_time:=true`。两端对时钟的选择必须一致。

| 参数 | 默认 | 生效方式与理由 |
| --- | --- | --- |
| mode | controlled | Launch 启动时选 controlled 或 passive，决定必需输入 |
| use_sim_time | true | 启动时选择 ROS 时钟域，仿真使用 true |
| bridge_joint_states | true | 被动模式才允许设 false，与 A 对齐 |
| start_core、start_health | true、true | Launch 进程开关，用于分开重启两端 |
| odom_topic | /odom | Launch 只重映射 C++ 订阅端，可指向测试转发器 |
| max_skew_s | 0.10 | YAML、Launch 或在线修改。必须有限且在 (0, min(joint_age_s, odom_age_s)] |
| warmup_s、future_s | 5.0、0.05 | 单调秒预热和仿真秒未来容差，给发现和跨话题调度留余量 |
| component_hz、summary_hz | 5.0、2.0 | 单调时间驱动，减少高频打印 |
| joint_age_s、odom_age_s | 0.5、0.5 | 仿真秒，约覆盖 50 个关节周期或 25 个里程计周期 |
| limit_rad、limit_m | 0.001、0.0001 | 有界旋转和滑动关节的越限容差 |
| clock_timeout_s、component_timeout_s | 0.8、2.0 | 单调秒，分别检测时钟和每个上游诊断项 |
| controller_hz | 1.0 | 每秒最多按此节奏安排正常查询 |
| service_timeout_s、controller_age_s | 1.5、3.0 | 单调秒，请求超时与最新结果最大年龄，后者需大于查询周期 |
| tf_age_s | 0.5 | 动态 TF 最大仿真年龄，静态关系不套用 |
| recovery_samples | 3 | 正整数，需要不同的新证据才能累计 |

除 max_skew_s 以外的监控参数需重新启动。修改 YAML 后重新构建并重启可避免使用旧安装文件。Launch 覆盖与在线写入可按下面验证。第一条在 B 替代原启动命令，后面在 C 执行。

```bash
ros2 launch embodied_tools monitoring.launch.py max_skew_s:=0.175
# 终端 C
ros2 param get /robot_state_monitor max_skew_s
ros2 param set /robot_state_monitor max_skew_s 0.2
ros2 param set /robot_state_monitor max_skew_s 0.6
ros2 param get /robot_state_monitor max_skew_s
ros2 param set /robot_state_monitor max_skew_s 0.1
```

第二次写入超过默认最大年龄，应被拒绝，再读仍为 0.2。调大阈值只改变跨源判断，不会让无效位置变为有效。

### 本机 Jazzy 接口核对

本机 ros2_control 4.50.0、ros2_controllers 4.43.1、gz_ros2_control 1.2.20、Gazebo Sim 8.15.0。以下为受控模式。R 表示 reliable，B 表示 best effort，V 表示 volatile，T 表示 transient local。深度是监控端使用的 KEEP_LAST 队列长度，部分发布端在 CLI 中只显示 UNKNOWN，不臆测其深度。

| 数据源和类型 | 发布或提供者 | 实测与用途 | 提供 → 监控请求 |
| --- | --- | --- | --- |
| /robot_description · std_msgs/msg/String | robot_state_publisher | 模型发布后可以晚加入 | R/T → R/T 1 |
| /joint_states · sensor_msgs/msg/JointState | joint_state_broadcaster | 约 100 Hz，frame_id=base_link，位置、速度可用 | R/T → B/V 5 |
| /odom · nav_msgs/msg/Odometry | base_controller | 约 50 Hz，odom → base_footprint | R/T → B/V 5 |
| /clock · rosgraph_msgs/msg/Clock | clock_bridge | 单次 CLI 采样约 1 kHz，物理步长 1 ms | R/V → B/V 1，另有 ROS TimeSource |
| /tf · tf2_msgs/msg/TFMessage | robot_state_publisher、base_controller | 另取 8 单调秒按 child_frame_id 计数，各轮和各臂约 19.7 Hz，base_footprint 约 50.0 Hz | R/V、R/T → TF2 默认 R/V 100 |
| /tf_static · tf2_msgs/msg/TFMessage | robot_state_publisher | 固定安装边，最新查询可返回时间零 | R/T → TF2 默认 R/T 100 |
| /controller_manager/list_controllers · controller_manager_msgs/srv/ListControllers | controller_manager | 只读异步请求，核对四个生命周期 | 标准服务 QoS |
| /embodiedos/monitoring/components · diagnostic_msgs/msg/DiagnosticArray | robot_state_monitor | 约 5 Hz，内部单向传输 | R/V 5 → R/V 5 |
| /diagnostics · diagnostic_msgs/msg/DiagnosticArray | controller_manager、system_health_monitor | 原有约 1 Hz 和项目约 2 Hz 分开发数组 | 均为 R/V，项目发布深度 5，监控自身不订阅 |

连续反馈优先拿到新帧，浅队列和 best effort 可兼容可靠与尽力发送的发布端。URDF 和固定 TF 需要晚加入后仍能取得上一次发布，双方使用持久化 QoS。诊断只保留近期结果，避免新订阅者把历史 OK 当作当前结论。`ros2 topic hz /diagnostics` 会混合两路频率，应按 status.name 过滤后再测。

官方参考可对照 [JointState](https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/JointState.html)、[Odometry](https://docs.ros.org/en/jazzy/p/nav_msgs/msg/Odometry.html)、[DiagnosticStatus](https://docs.ros.org/en/jazzy/p/diagnostic_msgs/msg/DiagnosticStatus.html)、[关节广播器](https://control.ros.org/jazzy/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html)、[控制器管理器](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html)、[QoS](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html)和[回调组](https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html)。本机可用 `ros2 interface show sensor_msgs/msg/JointState` 等命令直接核对。

## 5. 四个动手实验

下列数字来自一次完整空场实验。不同启动的仿真起点、DDS 发现和采样相位不同。时间戳是本次运行的仿真秒，检测和恢复延迟另标单调秒。

本节的手动操作和所列实测使用世界默认实时因子 1.0。另有几轮 WSL 回归中，客户端看到关节或 Gazebo 位姿与 ROS 时钟相差约 0.28 至 0.33 仿真秒，超过 Task 05 的 0.25 秒限制，按设计中止。切回直连 /odom 后也出现过这种情况。不要根据一次运行成功推断机器能持续满足实时调度要求。

### ① 静止、直行与停车

初始条件为受控空场，监控 OK。C 持续观察 components，D 每次只运行一条。键盘按 W 后空格停车、Q 退出，确认退出后再运行 base。

```bash
# C
ros2 topic echo /embodiedos/monitoring/components
# D
ros2 run embodied_control keyboard
ros2 run embodied_control control_demo --ros-args -p scenario:=base
```

静止时 `base.motion=stationary`，last_valid_s 仍前进。伪终端续按 W 时 linear_m_s=0.150000，四轮最大绝对速度为 2.000000 rad/s。空格后回到 stationary 且最大轮速低于 0.1 rad/s。base 演示还会后退、左右转和走弧线。看 angular_rad_s 与左右轮速符号。结束后等发令进程退出、反馈回到静止。独立世界位姿和侧滑验证见[控制指南](control.md)。

### ② 肩关节、末端与夹爪

初始条件为底盘已停、无其他控制客户端。C 查看 /diagnostics 的项目数组，D 依次运行以下命令。可另开一个同域终端用最后一条命令观察 TF。

```bash
ros2 run embodied_control control_demo --ros-args -p scenario:=arm
ros2 run embodied_control control_demo --ros-args -p scenario:=gripper
ros2 run embodied_control control_demo --ros-args -p scenario:=combined
ros2 run embodied_tools tf_inspector --ros-args -p use_sim_time:=true -p source_frame:=tool0
```

arm 演示中 arm_joint_2.rad 从约 −0.55 到 0.32 rad，监控采到 18 个不同的末端位置。gripper 的 left_finger_joint.m 从 0 到 0.03 m。combined 中车速达到 0.12 m/s，随后收臂闭合。相机相对 base_footprint 始终为 (0.28, 0, 0.121) m，因为它与底盘固定连接。原 TF 工具默认目标为 base_link，因此相机 z 为 0.026 m，差值是 base_link 离地高度 0.095 m。最后一次组合动作结束即回到收纳、闭合、停车状态。

### ③ 只切断监控的里程计

初始条件为 A 继续运行、机器人静止。先 Ctrl+C 关掉原 B，C 继续观察 /diagnostics。B 重启时只改变监控订阅端，D 运行实验脚本。

```bash
# B
ros2 launch embodied_tools monitoring.launch.py odom_topic:=/test/monitoring/odom
# D
/usr/bin/python3 ros2_ws/src/embodied_simulation/test/odom_relay.py
```

等系统 OK，再 Ctrl+C 停止 D。转发器只把真实 /odom 复制到 /test/monitoring/odom，原发布和其他消费者保持不变。重新执行 D 的原命令即可恢复，不重启监控。

| 仿真时刻 | 观察到的诊断 |
| --- | --- |
| 139.513 s | system=ok，base=ok，age_s=0.019，wheels 和 tf 均 ok |
| 140.512 s | base=stale，age_s=0.939，system 的原因为 base=stale,snapshot=incomplete。轮、臂、爪、控制器和 TF 仍正常 |
| 143.513 s | system=ok，base=ok，age_s=0.019 |

该轮从请求停止转发到看到 STALE 约 1.000 单调秒，从重启转发进程到恢复约 3.000 单调秒，包含进程启动、发现、慢速服务应答和三组新证据。对应的相邻状态切换在仿真时间上分别相差 0.999 和 3.001 s。恢复默认输入时先关掉测试 B 和 D，按第 1 节重新启动 B。

### ④ 暂停、复位与观察者失联

受控空场静止，监控正常。D 中定义函数并逐条执行，暂停后保留至少 3 秒再恢复。

```bash
world_control() {
  gz service -s /world/empty_world/control --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 4000 --req "$1"
}
world_control 'pause: true'
world_control 'pause: false'
```

本轮时钟停在 143.678 s，报告 clock_not_advancing，base、wheels 和 tf 仍为 ok。2.1 单调秒内至少 4 次汇总，时间戳相同。恢复后于 145.790 s 回到 OK。若桥在暂停时停发，会看到 clock_missing。

**原生 reset** 使用第 1 节的被动带关节桥配置，等待 OK 后，在 D 逐条执行。等待 A 输出 `ready, initial=False` 再恢复。

```bash
world_control 'pause: true, reset: {all: true}'
world_control 'pause: false'
```

在被动实例中时钟从 2.585 s 附近回到 0.000 s，出现 clock=reset 和重新等待反馈。约 0.496 单调秒完成机器人重建，从请求 reset 到恢复健康共约 1.996 单调秒，届时仿真时间为 1.237 s。受控实例沿用 Task 05 的整场退出策略，遇到这种 reset 后需重新启动仿真。监控不得代为重启。仅在可见的时钟回退或新进程启动时才能可靠区分周期。

**受控 reset 与重启** 另做一轮，先开受控 B，暂不开 A。首条汇总后 5.5 单调秒看到 clock_missing、waiting_urdf 和 service_unavailable。启动 A，等到 OK，再只执行上面的 reset 请求。仿真时间回到 0.000 s，监控报 reset，A 退出后报 clock_missing 和 service_unavailable。保留 B，在 A 重新运行第 1 节受控启动命令。本次从启动新仿真进程到监控恢复 OK 用了 9.839 单调秒，此时仿真时间为 4.846 s。这个耗时包括进程启动和控制器加载，与被动仿真内的实体重建分开计时。

**单独停 C++** 回到正常受控空场，结束原 B。将两个进程分开启动，C 保持观察。

```bash
# B 只启动 Python
ros2 launch embodied_tools monitoring.launch.py start_core:=false
# D 只启动 C++
ros2 launch embodied_tools monitoring.launch.py start_health:=false
```

等 OK 后 Ctrl+C 停 D，约 2 单调秒后项目组件报告 component_missing。自动测试在仿真 134.012 s 发现失联，重启 C++ 并接通实验 ③ 的转发器后，139.513 s 恢复。若复用实验 ③，先执行默认输入的恢复步骤，避免尚未停止转发就切回原配置。

**单独停 Python** 在 B 按 Ctrl+C，再在 C 执行以下外部检查。控制器管理器仍可能发布 /diagnostics，因此必须过滤项目名。显式传入消息类型，避免最后一个发布者退出后 CLI 无法推断类型而提前退出。返回 124 表示在给定时限内没有看到项目汇总，也可能是域、发现或 QoS 问题。在仅启动 Python 的隔离域内，实测运行、停止和重启后的退出码依次为 0、124、0。

```bash
timeout 8 ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray --once \
  --filter "any(s.name=='embodiedos/system' for s in m.status)"
echo $?
```

## 6. 出现异常先查什么

| 现象 | 第一条排查命令 | 看哪些字段 | 可能原因 | 修复后确认 |
| --- | --- | --- | --- | --- |
| Package not found | `ros2 pkg prefix embodied_tools` | 包的安装路径 | 只加载了 Jazzy 或另一个项目 | 加载本项目 install/setup.bash 后路径在 ros2_ws/install 下 |
| 节点不存在或没有消息 | `ros2 node list` | 两个监控节点、robot_state_publisher | 新 CLI 的 DDS 图发现未完成、域不同、仿真未启动 | 确认所有终端域一致，等待发现并重查。echo 能收到带新时间戳的状态 |
| QoS 不匹配 | `ros2 topic info /joint_states --verbose` | 发布者与订阅者的 reliability、durability | 订阅方要求高于提供方能力 | 恢复兼容配置，检查 fresh 与 required 相等 |
| 控制器 inactive | `ros2 control list_controllers` | 名称、active 和 controllers 中的单项结果 | 插件缺失、接口未认领、仿真未完成激活 | 先按控制指南修复，再等待新列表及系统恢复 |
| TF 查不到 | `ros2 run tf2_ros tf2_echo base_footprint tool0 --ros-args -p use_sim_time:=true` | unknown_frame、disconnected、dynamic_stale | 帧名错误、链断开、动态反馈停止 | 新时间戳推进且对应 age_s 回落 |
| 消息仍在但数据卡在过去 | `ros2 topic echo /embodiedos/monitoring/components --once` | raw_stamp_s、last_valid_s、since_rx_wall_s、stamp_stuck | 转发器重复旧帧或时钟域不一致 | 两次读取 last_valid_s 递增，age_s 小于阈值 |
| 演示提示“仿真已暂停或反馈过期”，而监控上一条仍为 OK | `ros2 topic echo /clock --once` | 同时看客户端日志 t 和 last，依次是关节、Gazebo 世界位姿、里程计时刻 | 操作客户端还检查世界位姿，要求三路与 ROS 时钟偏差均不超过 0.25 s。2 Hz 汇总可能错过短时偏差 | 确认世界正在运行、时钟和反馈持续推进。保留[客户端保护条件](../ros2_ws/src/embodied_control/embodied_control/client.py)，在独立空场重新验证演示完成与停车 |
| 基座与手臂各自正常但汇总 WARN | `ros2 param get /robot_state_monitor max_skew_s` | snapshot.skew_s、unsynced | 上游延迟或采样相位差 | 修复时间基准，确认时间差符合应用要求 |
| 仿真暂停 | `ros2 topic echo /clock` | 消息是否存在、数值是否前进 | 世界暂停或时钟桥中断 | 核对 Gazebo 世界状态，恢复后应出现新采样与恢复计数 |
| 整场重置 | `ros2 node list` | clock=reset、实体重建日志、controller_manager 是否还在 | 时间回退、动态实体被删除 | 被动模式恢复播放，受控模式按控制指南干净重启 |
| 组件失联 | `ros2 topic info /embodiedos/monitoring/components --verbose` | 发布者数量、component_missing、since_rx_wall_s | C++ 退出、配置重映射错误或重复启动 | 恢复唯一发布者，等每个组件重新出现 |
| 项目汇总不见了 | `ros2 node info /system_health_monitor` | 节点是否存在，是否发布 /diagnostics | Python 已退出或发现延迟 | 用第 5 节带过滤和超时的外部命令验证 |

## 7. 自动验收与可复查的数据

停止手动仿真后，在仓库根目录执行以下命令。测试在独立的 ROS 域和 Gazebo 分区运行，超时按单调时间计算。CI 与本地使用同一入口，远端结果需以实际运行记录为准。

```bash
scripts/setup_env.sh
scripts/build.sh
PYTEST_ADDOPTS=-s scripts/test.sh
```

单独定位时，先加载第 1 节环境，再按需要执行一项。测试中的合成消息只写 /fixture 下的主题，真实实验只复制 /odom 到独立的测试话题。测试转发器不安装为运行时节点。

监控集成测试仅在四个自动演示期间通过本测试空场的 `/world/empty_world/set_physics` 将目标实时因子调到 0.5，让 ROS 回调有更多墙钟时间处理每个仿真步。物理步长保持 1 ms，轨迹、控制周期、超时和健康判据均不变。测试用汇总中的仿真时间与本机单调时间核实速率，演示后调回 1.0 并再次核实。键盘、60 秒稳态采样、故障实验和原 Task 05 回归都使用默认速率。运行时监控不会调用这个服务。

```bash
ros2_ws/build/embodied_core/test_monitor
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_tools/test/test_health.py
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_tools/test/test_monitoring.py
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_simulation/test/test_monitoring_sim.py
```

- [C++ 单测](../ros2_ws/src/embodied_core/test/test_monitor.cpp)覆盖乱序、部分关节、非法数据、限位、里程计和时间。
- [判据单测](../ros2_ws/src/embodied_tools/test/test_health.py)使用可控单调时刻，覆盖时钟状态、优先级、恢复、无服务、迟到响应、结果过期与请求数量。
- [跨进程故障测试](../ros2_ws/src/embodied_tools/test/test_monitoring.py)运行安装后的两个监控进程，注入不同步、缺少肩关节、单项诊断丢失、重复发布、时间戳卡住、TF 异常、延迟应答与时钟回退，验证 Python 汇总离线检测。
- [Gazebo 集成测试](../ros2_ws/src/embodied_simulation/test/test_monitoring_sim.py)运行真实模拟器、键盘伪终端、四个演示、断流、暂停、单侧重启及被动 reset。正常演示直接订阅 /odom，只有断流实验使用转发器。一次正常采样 60.008 单调秒，关节约 99.92 Hz、里程计约 49.98 Hz、组件约 5 Hz、项目汇总约 2 Hz，120 个项目汇总均为 OK，未发生超时。间隔约 51 秒读取两次进程常驻内存，C++ 均为 36,856 KiB，Python 均为 80,700 KiB。短期采样无法排除长期泄漏。测试结束检查自建进程组。

## 8. 后续状态接口能使用什么

[Snapshot](../ros2_ws/src/embodied_core/src/state_checks.hpp)是进程内数据，其他进程不可直接读取。[Task 07 应用接口](robot_interfaces.md)从 C++ 读取独立轴齐全的单次采样和里程计，用内部类型化话题转交 Python。避免把诊断文本反向解析成控制状态。

| 内部数据 | 来源与单位 | 必需性和时间规则 |
| --- | --- | --- |
| axes[name].position | /joint_states，轮与臂 rad，滑动指 m | 受控模式独立轴必需，被动模式跟随关节桥。先检查 stamp、valid 和组结构校验，不能直接把默认数字当观测 |
| axes[name].velocity、effort | 同名反馈，rad/s 或 m/s，N·m 或 N | 可选，缺失保持空值。无速度无法判断该轴静止 |
| axes[name].mimic | URDF 主从关系，关节名称 | 从动轴不计为额外必需驱动。收到的从动位置仍需检查时效 |
| odom.pose.pose | /odom，m 和无量纲四元数 | 受控必需，表达于 odom，使用 base.stamp 和 base.valid。轮式估计存在滑移 |
| odom.twist.twist | /odom，m/s、rad/s | 受控必需，表达于 base_footprint，与同帧 pose 共用源时刻 |
| raw、stamp、received、accepted | 各路原始源时刻、最后有效源时刻、最近接收和接受的本机单调时刻 | 前两项是 ROS 秒。后两项只在本机计算间隔，不能跨进程传播后直接相减 |
| skew_s、age_s、reason、last_rejection、motion、recovery | 根据快照、有效性和各自时钟计算 | 诊断摘要。跨源不同步必须显式降级，旧数据不能被标成新测量 |
| TF、控制器表、汇总等级 | Python 读取 TF2 和 ListControllers | 独立的诊断证据。末端如需与目标样本同步，应按观测时刻重新查 TF |

本阶段未创建新的 msg、srv、action 或运动许可接口。
