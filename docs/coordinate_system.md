# EmbodiedBot 的 TF2 坐标变换

## 1. 从一个物体看坐标系

相机光学系中有个点 `(0.10, 0.05, 0.80)` m。要回答“它相对机械臂基座在哪里”，还需要知道相机装在哪里、光轴朝哪里，以及观测发生的时刻。

- **Frame** 用一个原点和三根正交轴定义坐标。**Transform** 给出两个 Frame 的相对位姿。
- **TF Tree** 把这些关系连接起来。一个子系只有一个父系，两个连通坐标系之间的路径唯一。固定安装产生静态边，活动关节产生动态边。经过动态边的组合也可能随时间变化。
- **TransformBroadcaster** 与 **StaticTransformBroadcaster** 分别发布动态和固定关系。**TransformListener** 把两个话题上的消息送入本进程的 **Buffer**，后者保存历史、插值并组合沿途变换。每个进程看到的历史从它开始接收数据时算起。

接口可对照 ROS 2 Jazzy 官方教程的 [Python Listener](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Listener-Py.rst) 和 [C++ Listener](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Listener-Cpp.rst)。

## 2. 实际坐标树

下图按 `view_frames` 的父子关系整理。S 表示静态边，D 表示动态边。普通展示从 `base_footprint` 开始。只有演示模式可增加第一条边。尺寸以[模型总装](../ros2_ws/src/embodied_description/urdf/embodied_bot.urdf.xacro)及[建模指南](robot_description.md)为准。

```text
odom                                  开发测试参考原点
└─ S base_footprint                   水平地面参考，供平面导航使用
   └─ S base_link                      箱体中心，底盘与传感器的公共参考
      ├─ D front_left_wheel_link       左前轮轴
      ├─ D front_right_wheel_link      右前轮轴
      ├─ D rear_left_wheel_link        左后轮轴
      ├─ D rear_right_wheel_link       右后轮轴
      ├─ S camera_link                 RGB-D 机身安装
      │  └─ S camera_optical_frame     视觉点和深度观测
      ├─ S lidar_link                  雷达扫描参考
      ├─ S imu_link                    惯性观测参考
      └─ S arm_base_link               机械臂运动学基座
         └─ D arm_link_1               基座旋转
            └─ D arm_link_2            肩俯仰
               └─ D arm_link_3         肘俯仰
                  └─ D arm_link_4      腕滚转
                     └─ D arm_link_5   腕俯仰
                        └─ D arm_link_6   末端滚转
                           └─ S tool0     法兰工具基准
                              └─ S gripper_link          掌体
                                 ├─ D left_finger_link   主动指
                                 ├─ D right_finger_link  联动指
                                 └─ S grasp_frame        夹持中心参考
```

沿用 [REP-103](https://www.ros.org/reps/rep-0103.html) 和 [REP-105](https://www.ros.org/reps/rep-0105.html) 的约定。长度用 m，角度用 rad，时间间隔用 s。Frame ID 不加前导斜杠。工具接受用斜杠分隔的相对名称，每段以英文字母或下划线开始，其余字符可含数字。话题名如 `/tf` 仍可用绝对路径。

## 3. 变换方向和数学

主体采用右手系，X 向前、Y 向左、Z 向上。`lookup_transform(A, B, time)` 取回 `T_A_B`，可以读作“把 B 中的数据表达在 A 中”。例如树上父系为 `base_link`、子系为 `camera_link`，父子边的平移就是相机原点在底盘系中的坐标。

```text
p_A = R_A_B p_B + t_A_B
[ p_A ]   [ R_A_B  t_A_B ] [ p_B ]
[  1  ] = [   0      1   ] [  1  ]
T_A_C = T_A_B T_B_C
R_B_A = R_A_Bᵀ
t_B_A = −R_A_Bᵀ t_A_B
```

矩阵从右往左作用。旋转矩阵三列分别是源系三根单位轴在目标系中的方向。固定轴 RPY 对应 `Rz(yaw) Ry(pitch) Rx(roll)`。ROS 四元数按 `(x,y,z,w)` 排列，单位四元数 q 与 −q 表示相同旋转。测试比较旋转矩阵或归一化四元数内积的绝对值。RPY 在俯仰接近 ±π/2 时不唯一，适合读日志。

## 4. 发布与订阅

```text
joint_state_publisher 或 joint_state_publisher_gui → /joint_states
                                                         ↓
展开的 URDF → robot_state_publisher → /tf 和 /tf_static → TransformListener
                                                            ↓
                                                      Buffer → 查询或点转换
```

| 边 | 当前唯一职责 | 仿真与后续接入 |
| --- | --- | --- |
| odom → base_footprint | 演示专用 demo_odom，用 static_transform_publisher 发固定边 | 被动仿真无此边，[受控仿真](control.md)由 base_controller 独占动态边 |
| 模型内 9 条 S 边 | robot_state_publisher 读取固定关节，发 /tf_static | 保持模型负责安装关系，复杂地形下重新评估地面参考 |
| 模型内 12 条 D 边 | robot_state_publisher 根据关节值发 /tf | 被动模式读取关节桥，受控模式读取 joint_state_broadcaster |
| map → odom | 当前不存在 | 未来由建图或定位模块负责 |

`/tf_static` 使用可靠传输和 Transient Local 持久性，发布者存活时晚加入者也能取得固定关系。`/tf` 的历史由各 Listener 自己积累。演示中两个静态发布端各有自己的子系集合。集成测试同时检查发布节点名单、每批子系、父子关系和话题。本机 Jazzy 的 rclpy 回调元数据没有提供发布端 GID，无法用它逐条认定来源，诊断时应结合启动配置。

同一 ROS 域只启动一套展示。先加载 [README](../README.md) 中的环境。以下是固定测试原点偏移 1 m、2 m，偏航 π/2 的无图形示例。

```bash
ros2 launch embodied_description tf_demo.launch.py \
  use_gui:=false use_rviz:=false use_cpp_inspector:=true \
  demo_odom_x:=1.0 demo_odom_y:=2.0 demo_odom_yaw:=1.5707963267948966
```

此时光学原点在 odom 中为 `(1, 2.28, 0.121)` m。默认三个偏移都为零。`use_demo_odom:=false` 可移除整条测试边。没有 `/odom` 消息、速度或定位积分。`use_python_inspector`、`use_point_transform` 默认开启，`use_cpp_inspector` 默认关闭。

## 5. 动态关节

从 `base_link` 看，四个轮心位于 `(±0.18, ±0.21, −0.020)` m。每个轮系绕自身 +Y 轴转动，轮心位置不变。转动一个轮子不会移动整个底盘。检测实际车体运动还需要独立的里程计来源。

改变肩关节时，从上臂到 `grasp_frame` 的姿态都会变化。上游臂座和固定传感器保持原位。右指跟随左指，沿相反的 Y 轴运动，掌体中的夹持中心保持不变。受控测试只启动状态发布器并写入独立关节值，避免与 GUI 争用同一话题。

## 6. 相机光学坐标

`camera_link` 与底盘同向，光学原点位于机身前方 0.015 m。光学坐标 X 向右、Y 向下、Z 向前。把模型中的固定旋转 `(−π/2, 0, −π/2)` 转成矩阵可得

```text
R_camera_optical = [ 0   0   1 ]
                   [−1   0   0 ]
                   [ 0  −1   0 ]
```

三列依次给出 −Y、−Z、+X。光学原点相对 `base_link` 平移 `(0.280, 0, 0.026)`。所以光学点 `(x,y,z)` 在底盘系中为 `(0.280 + z, −x, 0.026 − y)`。这是当前模型的独立验算式，运行节点通过 TF2 查表并组合变换。

## 7. 转换同一个三维点

`PointStamped` 表示位置，应用旋转和平移。`Vector3Stamped` 表示向量，只旋转。`PoseStamped` 包含位置和姿态。`TransformStamped` 描述参考系间的变换。节点用 `do_transform_point` 转换一个带时间戳的点。

| 表达坐标系 | X（m） | Y（m） | Z（m） |
| --- | ---: | ---: | ---: |
| camera_optical_frame | 0.100000 | 0.050000 | 0.800000 |
| base_link | 1.080000 | −0.100000 | −0.024000 |
| arm_base_link | 1.140000 | −0.100000 | −0.084000 |
| tool0 | 0.867100 | −0.100000 | −0.232148 |

表中数据来自无图形演示的实际输出。六轴为 `[0, 0.38, −0.68, 0, 0.58, 0]` rad，轮角为零，单指位移 0.026 m。测试给构造点赋予同一次 JointState 的非零时间戳，三个输出保留该时刻。工具没有接入真实相机。负 Z 表示低于对应原点，点仍高于地面 0.071 m。

先按 README 启动演示和输出监听，再发点。RViz2 以 `base_footprint` 为 Fixed Frame，滚轮向下缩小视图，直到看到车前方约 1.08 m 处的点。青色半透明外球和橙色内球应同心。拖动肩关节时检查 `tool0` 坐标轴与查询输出。在 TF → Frames 中按需选择轮轴、传感器和臂节。测试 odom 有偏移时也可把 Fixed Frame 切到 `odom`。

未来视觉模块可把深度观测从光学系转换到底盘系，再转到臂座系作为抓取候选点。点本身不能确定可达性、工具朝向或安全轨迹。

## 8. 时间、等待和参数

| 启动参数 | 默认值与语义 |
| --- | --- |
| target_frame | base_link，三个工具通用 |
| source_frame | tool0，仅查询器使用，点转换从消息头读取 |
| query_frequency | 1.0 Hz，范围 0.01 至 100，查询等待会降低实际频率 |
| query_latest | true 取最新公共时刻，false 在回调开始时取 ROS 当前时刻 |
| lookup_timeout | 0.5 s，范围 0 至 5，零表示立即查询 |
| max_age | 1.0 s，须正且有限，限制最新动态链与节点当前时钟的绝对偏差 |
| input_topic / output_topic | /embodiedos/dev/input_point 和 /embodiedos/dev/transformed_point，重映射后必须不同 |
| use_sim_time | 展示和演示默认 false，[仿真入口](simulation.md)的状态发布器和 RViz 使用 /clock |

ROS 参数有类型，浮点数请写成 `1.0`。各工具的业务参数只在启动时读取。另开点转换实例时需使用不同节点名与输出话题，例如

```bash
ros2 run embodied_tools point_transform --ros-args -r __node:=point_in_arm \
  -p target_frame:=arm_base_link -p output_topic:=/embodiedos/dev/point_in_arm
```

- **零时间戳**请求最新公共时间，可能落后于当前时钟。输出使用 TF 实际返回的时间。纯静态路径可返回零，表示关系不随时间变化。
- **非零时间戳**指定观测时刻。Buffer 可在缓存样本间插值。早于缓存或晚于最新样本会触发外推错误。超时后丢弃点，禁止回退到最新值。有效历史查询不受最新帧年龄限制。
- **等待**只用于给发现和后续样本留时间。Python 采用双线程 Executor，让 Listener 在业务回调等待时继续接收。C++ 由 Listener 自带线程接收，使用单调时钟限制轮询。无 `/clock` 时不要开启仿真时间。测试的等待上限独立于仿真时钟。

## 9. 排查步骤

在另一个加载环境的终端运行。持续查询用 Ctrl+C 结束。`view_frames` 会在当前目录生成 GV 和 PDF，建议在临时目录运行。

```bash
ros2 node info /robot_state_publisher
ros2 topic echo /joint_states --once
ros2 topic echo /tf --once
ros2 topic echo /tf_static --qos-durability transient_local --qos-reliability reliable
ros2 topic info /tf --verbose
ros2 topic info /tf_static --verbose
ros2 run tf2_ros tf2_echo base_link tool0
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
ros2 run tf2_ros tf2_monitor base_link tool0
(cd "$(mktemp -d)" && ros2 run tf2_tools view_frames)
```

| 现象 | 先检查 |
| --- | --- |
| Frame does not exist | 核对名称、ROS_DOMAIN_ID、节点启动和 DDS 发现 |
| 树不连通 | 检查父系，普通展示没有 odom |
| Extrapolation into future | 对齐时钟，确认后续样本能在超时前到达 |
| Extrapolation into past | 观测早于监听器历史，检查传输延迟和缓存 |
| Fixed Frame 错误 | 恢复 base_footprint，核实演示边开关 |
| 机械臂 TF 不更新 | 检查 JointState 名称、时间戳和唯一发布端 |
| 静态 TF 无法读取 | 确认发布者存活，显式指定上面的两项 QoS |
| 坐标跳变 | 查找争用同一子系的发布端或不一致的时间源 |
| 点方向错误 | 检查光学三轴和目标、源参数顺序 |
| 查询超时或疑似死锁 | 检查 Listener 是否有线程执行回调，检查 /clock |
| 最新动态 TF 被拒绝 | 对照返回时间和节点时钟，确认发布频率及 max_age |

## 10. 源码阅读顺序

1. [演示 Launch](../ros2_ws/src/embodied_description/launch/tf_demo.launch.py) 用 IncludeLaunchDescription 复用展示入口，先理解真实里程计接入时要关闭哪一条边。
2. [共用查询逻辑](../ros2_ws/src/embodied_tools/embodied_tools/tf_common.py) 跟踪 Buffer、Listener、超时和执行器生命周期，理解异步接收如何支持历史查询。
3. [Python 查询器](../ros2_ws/src/embodied_tools/embodied_tools/tf_inspector.py) 从 Timer 看时间选择、旋转表示和节流日志，便于日后检查传感器安装。
4. [C++ 查询器](../ros2_ws/src/embodied_core/src/tf_inspector.cpp) 对照 rclcpp 时钟、独立监听线程与逆序析构，理解如何在 C++ 节点中安全查询。
5. [点转换](../ros2_ws/src/embodied_tools/embodied_tools/point_transform.py) 从输入消息跟到输出消息，重点检查采集时间和坐标语义，为视觉模块提供参考。
6. [数学测试](../ros2_ws/src/embodied_tools/test/test_point_transform.py) 与[运行测试](../ros2_ws/src/embodied_description/test/test_tf_integration.py) 分别用已知变换和实际 URDF 独立验算，后续变更安装参数时复用。
