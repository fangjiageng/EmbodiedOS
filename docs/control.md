# Task 05 · 在 Gazebo 中驱动 EmbodiedBot

只在本机隔离的 Gazebo Harmonic 仿真运行。用空场、默认出生点和空载夹爪做实验。本指南的独立调试入口在室内和工作台只验证静止加载。工作台的受管预设另见[机械臂实验](arm_kinematics.md)。这里没有真机驱动、避障、任意轨迹碰撞规划或物体抓取能力。软件停车仅适用于本仿真。

## 1. 先运行，再看反馈

在仓库根目录使用 Ubuntu 24.04、Jazzy、系统 Python。基础环境见[开发指南](development.md)。已有 Task 04 与 ros2_controllers 的机器若只缺插件，可安装 `sudo apt install ros-jazzy-gz-ros2-control`。普通首次安装由 rosdep 解析全部包清单。

```bash
scripts/setup_env.sh --install  # 已有依赖时改用 scripts/setup_env.sh
scripts/build.sh
```

**每个终端**均在仓库根目录运行以下几行。Launch 和三个客户端在未设置环境时也会选用下列默认值。显式导出便于 ROS CLI 和 gz 加入同一实例。先关闭此前的展示、TF Demo 和仿真。若该域已有其他设备或进程，换用空闲的非零域并同步修改分区。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=97
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
```

**终端一**每次只执行一条。等待 `embodied_bot ready, initial=True`。默认有 GUI，追加 `gui:=false` 可运行纯服务端。`use_rviz:=true` 可选。切换模式前用 Ctrl+C 完整退出。

```bash
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=true
# 如果要对照被动下摆，退出后改用以下命令
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=false
```

**终端二**仅在受控模式且仿真时间推进时执行。诊断应给出一个管理器、active 的 EmbodiedBotSim、四个 active 组件、11 个实际认领的命令接口及反馈时间。随后每次任选一个客户端，等它退出后再选下一个。

```bash
ros2 run embodied_control control_check
ros2 run embodied_control keyboard
ros2 run embodied_control control_demo --ros-args -p scenario:=base
ros2 run embodied_control control_demo --ros-args -p scenario:=arm
ros2 run embodied_control control_demo --ros-args -p scenario:=gripper
ros2 run embodied_control control_demo --ros-args -p scenario:=combined
```

| 入口 | 操作与成功依据 |
| --- | --- |
| keyboard | W/S 前后、A/D 左右转，空格发零，Q 或 Ctrl+C 退出并恢复终端。持续按键依赖系统重复输入，短按到首次重复之间可能先停一次。 |
| base | 前进、后退、左转、右转、左弧线，每段约 3 个仿真秒，段间等实测停车。查看 world 与 odom。 |
| arm | 收纳，再按准备、收纳两个目标走多点轨迹。核对结果码、实测角、误差和 tool0。 |
| gripper | 净开口依次为 60、30、0、60 mm。日志独立输出左右指行程和实际净开口。 |
| combined | 收纳 → 0.12 m/s 前行 1.6 s 并确认停车 → 准备 → 打开 → 闭合 → 收回。每步完成才继续。 |

客户端先验证仿真硬件、Action、反馈、空场实体和 /cmd_vel 的连接。同一 ROS 域的项目客户端用本机套接字互斥。启动运动前请退出订阅 /cmd_vel 的临时工具，避免额外读者触发保护。该机制无法阻止任意第三方进程事后抢写话题。必须显式选择演示项目，失败时程序返回非零并记录已完成步骤。已接管时会请求零速，尝试取消活动目标并核验停车。时钟停止或反馈丢失时无法确认物理停车，应重启仿真。

**终端三**按需查看运行图。暂停时可以查服务，等待新帧的命令需要先恢复仿真。

```bash
ros2 control list_controllers
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 topic info /joint_states --verbose
ros2 topic info /cmd_vel --verbose
ros2 action list -t
ros2 param get /controller_manager update_rate
ros2 param get /base_controller cmd_vel_timeout
ros2 param get /base_controller open_loop
ros2 topic echo /base_controller/cmd_vel_out --once
ros2 run tf2_ros tf2_echo base_link tool0 --ros-args -p use_sim_time:=true
```

## 2. 从一条速度命令到四个轮子

[启动入口](../ros2_ws/src/embodied_simulation/launch/simulation.launch.py)从安装空间传入[控制宏](../ros2_ws/src/embodied_control/urdf/ros2_control.xacro)和[参数](../ros2_ws/src/embodied_control/config/controllers.yaml)。两种模式共用 Xacro、实体生成、时钟桥和内部 TF。被动模式见[仿真指南](simulation.md)。受控模式关闭原 ROS 关节桥，即使传了 `bridge_joint_states:=true` 也会打印覆盖提示。

```text
键盘 / 演示 → /cmd_vel (TwistStamped) → base_controller
                    限速与超时检查 → 左侧前后轮 / 右侧前后轮 velocity
                                          ↓
                            GazeboSimSystem → 物理引擎
                                          ↓
                        12 个活动关节 position、velocity
                       ↙                                ↘
     joint_state_broadcaster                        base_controller
         /joint_states                              四轮转角积分
               ↓                                      ↓
     robot_state_publisher                        /odom 和 /tf
   内部 /tf、固定 /tf_static                 odom → base_footprint
```

Gazebo 插件在进程内创建唯一的 controller_manager。世界物理步长 1 ms，管理器配置 100 Hz，名义上每 10 个物理步更新一次控制器。三个阶段形成闭环。

```text
read 读取关节实测值 → update 计算本轮目标 → write 写回速度或位置伺服命令
  ↑                                                        ↓
  └────────────── 下一轮反馈 ← Gazebo 接触和动力学步进 ─────┘
```

[生成节点](../ros2_ws/src/embodied_simulation/scripts/robot_spawn.py)确认世界、实体和时钟，允许零指令步进。激活前保持关节，初值均为零。随后[启动逻辑](../ros2_ws/src/embodied_control/embodied_control/manager.py)查硬件，先启动广播器，再成组激活三个执行控制器，检查 spawner 返回码、资源、反馈和 Action。没有额外的 ros2_control_node、Gazebo DiffDrive 或临时 odom。

**动手看**　切换两种模式，比较 `ros2 topic info /joint_states --verbose` 的发布者。被动时来自 joint_bridge，受控时来自 joint_state_broadcaster。简单说，每轮控制都要读回关节实际走到了哪里。

| 关节 | 命令 | 状态 | 实例与外部入口 |
| --- | --- | --- | --- |
| front_left_wheel_joint、rear_left_wheel_joint | velocity，rad/s | position、velocity | base_controller 左侧，/cmd_vel |
| front_right_wheel_joint、rear_right_wheel_joint | velocity，rad/s | position、velocity | base_controller 右侧，/cmd_vel |
| arm_joint_1 至 arm_joint_6 | position，rad | position、velocity | arm_controller，/arm_controller/follow_joint_trajectory |
| left_finger_joint | position，m | position、velocity | gripper_controller，/gripper_controller/gripper_cmd |
| right_finger_joint | 无 | position、velocity | URDF mimic，插件驱动从动轴 |
| 上述全部关节 | 广播器不认领命令 | 24 路状态 | joint_state_broadcaster → /joint_states，sensor_msgs/msg/JointState |

## 3. 为什么转弯时 odom 和世界位姿不同

俯视时车头朝上。四根轮轴均沿 +Y，四轮各自反馈。左右轮心距 W = 0.42 m，前后轴距 0.36 m，半径 r = 0.075 m。控制器使用实际轮距，未对滑移做拟合。

```text
       直行 +X ↑                       原地左转 ↺
     左前 ↑   ↑ 右前                 左前 ↓   ↑ 右前
          │   │                           │   │
     左后 ↑   ↑ 右后                 左后 ↓   ↑ 右后

v = linear.x (m/s)                 w = angular.z (rad/s)
左侧 ωL = (v − wW/2) / r           右侧 ωR = (v + wW/2) / r
```

在 `geometry_msgs/msg/TwistStamped` 中只填写这两个速度分量和仿真时间戳。DiffDriveController 将私有命令和里程计通过 remap 接到 /cmd_vel 和 /odom。`open_loop=false`、`position_feedback=true`，四轮角位移积分给出 `nav_msgs/msg/Odometry`。模型原点在 base_footprint，水平偏移为零。测试把 /world/empty_world/pose/info 与 /odom 截取到共同时间段，两端偏差小于 25 ms，各自在起始朝向下计算相对位移并逐帧展开偏航。

**动手看**　运行 base 并在另一终端观察 `ros2 topic echo /joint_states`，按 name 对应 velocity。直行 0.15 m/s 时实测四轮约 +2 rad/s，原地左转 0.4 rad/s 时左侧 −1.12、右侧 +1.12 rad/s。约 3 秒后世界偏航约 0.81 rad，轮式估计约 1.21 rad，底盘原点还漂了约 8 cm。四轮转弯要横向滑动，轮子转过的距离只能估计车体运动。

## 4. 两条停车路径与重置

[键盘](../ros2_ws/src/embodied_control/embodied_control/keyboard.py)选用短按续租。安装的 teleop_twist_keyboard 能发带戳消息，本项目还需要按键失效、仿真时钟检查和演示互斥。输入有效时约每 50 ms 墙钟发一次，使用当前 ROS 仿真时间戳。超过 250 ms 没有按键续租，或时钟停滞约 150 ms，清空意图并请求停车。反馈过期也会清空意图。时间回退会退出。恢复后需要新输入。

控制器限制 |v| ≤ 0.30 m/s、|w| ≤ 0.60 rad/s，加减速绝对值分别为 0.50 m/s² 和 1.0 rad/s²。速度目标接收零值时立即开始受限减速。若发布端突然消失，控制器按最后一个时间戳独立判断 `cmd_vel_timeout=0.5` s。暂停期间仿真时间不推进，不能靠此超时消除缓存。

| 空场实验 | 最后非零消息之后的行为 |
| --- | --- |
| 正常行驶后发零 | 约 0.05 s 后收到零指令。0.15 m/s 减到零需要约 0.30 s，0.4 rad/s 需约 0.40 s。 |
| 超限请求后断流，刻意不发零 | 请求 0.6 m/s 或 −1 rad/s，限至 0.3 或 −0.6。约 0.5 s 后开始减速，再用约 0.6 s 归零。 |

**动手看**　按 W 再空格，观察 /base_controller/cmd_vel_out 上的速度斜坡。运行第 7 节的无图形测试，比较 `brake normal`、`brake drop` 和 `timeout to first deceleration`。发零会立刻请求减速，断流还要等控制器判定失联。

**暂停和恢复**　终端一可追加 `paused:=true`。受控模式先零指令步进至控制器与真实反馈就绪，再暂停，此时仿真钟可能已前进数秒。常规操作先停车再暂停，运动中暂停后让客户端完成清零，恢复时允许剩余速度按限幅减到零。终端二可用以下命令逐条操作。

```bash
world_control() {
  gz service -s /world/empty_world/control --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 4000 --req "$1"
}
world_control 'pause: true'
world_control 'pause: false'
```

**干净重置**　先退出客户端，终端一按 Ctrl+C 等待结束，再重新启动。验证 Gazebo 整场复位时，也可在定义了上述函数的终端执行 `world_control 'pause: true, reset: {all: true}'`。本机 Harmonic 会移除动态实体，生成节点确认缺失后保持暂停、退出整组进程。等终端一返回后重新启动。这样会销毁旧的管理器和目标缓存。禁止沿用旧客户端。仅验证这一带暂停的全场重置路径，未验证任意时间跳变后的原地热恢复。

## 5. 从关节角到 tool0

[客户端](../ros2_ws/src/embodied_control/embodied_control/demo.py)按名称读取当前角度，使用 `control_msgs/action/FollowJointTrajectory`。JointTrajectoryController 在六轴给定点间插值，硬件插件把位置误差转换为 Gazebo 关节速度命令，位置比例增益 0.3。未认领时 `hold_joints=true`。仿真初始零位与 RViz 滑块展示姿态分开。

| 姿态（rad） | 轴 1 | 轴 2 | 轴 3 | 轴 4 | 轴 5 | 轴 6 | tool0 相对 base_link 约值（m） |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| STOWED 收纳 | 0 | −0.55 | 0.82 | 0 | −0.58 | 0 | (0.1333, 0, 0.3464) |
| READY 准备 | 0.45 | 0.32 | −0.55 | 0 | 0.44 | 0 | (0.2688, 0.1588, 0.4334) |
| 角度绝对上限 | π | π/2 | 2.2 | π | π/2 | π | |
| 速度上限（rad/s） | 1.5 | 1.2 | 1.2 | 1.5 | 1.5 | 2.0 | |

每个点都给出零端点速度和加速度。五次插值的峰值速度等于平均速度的 1.875 倍。分段时长取六轴 `2.5 × |Δq| / 速度上限` 的最大值，至少 0.8 s。客户端先拒绝关节顺序或数组错误、非有限值、越界、倒序时间和超速。控制器逐轴限制路径误差 0.12 rad、目标误差 0.03 rad，允许额外 1 s。客户端还要求有反馈、最终 SUCCEEDED、错误码 0 和六维角度误差范数 ≤ 0.05 rad。取消时等确认和 CANCELED，再观察 0.6 s，下一条轨迹从实测值出发。

**动手看**　运行 arm，同时用 tf2_echo 观察 tool0。测试还单独转动第一轴 0.15 rad，检查准备姿态的 2 s 保持效果。关节角规定各节怎么转，TF 告诉你末端走到了哪里。

## 6. 一根手指的行程与两指净开口

```text
     +Y ←                                       → −Y
 [左指 12 mm] │←── qL ──→ 中心 ←── qR ──→│ [右指 12 mm]
    主动             净开口 = qL + qR             从动
```

零位中心分别在 ±6 mm，内侧面相接。左右轴相反，URDF 的 mimic 倍率 1、偏移 0。每指 0～40 mm，理想净开口 0～80 mm。给 `control_msgs/action/ParallelGripperCommand` 的 `command.position` 只写左指行程，60 mm 净开口对应 0.030 m。客户端按每步至多 2 mm 分段发送，检查 reached_goal，禁止把 stalled 当作成功。控制器单指容差 0.4 mm，堵转超时 1 s。Action 失败会打印状态与结果，等待超时走取消路径。

DART 对原生 mimic 约束仍会报不支持。此处 gz_ros2_control 根据主动轴位置和从动轴误差生成跟随速度。两指均有物理关节反馈，而 robot_state_publisher 可以按 URDF 推导右指 TF。独立验收读取 Gazebo 两个 finger_link 与合并后掌体所在的 arm_link_6，投影到随腕旋转的开合轴。两中心距离减 12 mm 得净开口。要求误差 ≤ 3 mm、两侧行程差 ≤ 1.5 mm，且与各自关节读数相差 ≤ 1 mm。腕部姿态会影响受力，演示选用水平开合以减少闭合端卡滞。

**动手看**　运行 gripper，对照日志 `left`、`right`、`link` 和 `gap`。半开目标 30 mm 时，两侧各移动约 15 mm。只看主动轴或右指 TF 无法证明另一根手指真的跟上了。空载开合没有测量抓力。

## 7. 复跑、定位问题与源码导读

关闭手动仿真后在仓库根目录执行。CI 同样运行完整无图形入口，桌面观察独立进行。`-s` 让 pytest 输出采样数据，可查看 `ros2_ws/log/latest_test/embodied_simulation/stdout_stderr.log`。

```bash
scripts/setup_env.sh
scripts/build.sh
PYTEST_ADDOPTS=-s scripts/test.sh
# 可选，已加载环境后只复跑受控仿真
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_simulation/test/test_control.py
```

自动化创建独立 ROS 域和随机 Gazebo 分区，等待服务和新反馈，用单调墙钟约束等待和退出。每个场景至少观察 1.2 个仿真秒的静止和反馈。空场验证有向直行位移 > 0.20 m、横漂 < 0.03 m、有向偏航 > 0.35 rad、四轮触地和底盘倾角。停车分别读取限速输出、四路轮速和约 100 ms 世界位姿差分。轮速绝对值 < 0.1 rad/s、车体线速 < 0.02 m/s、偏航角速 < 0.05 rad/s，各自持续至少 0.5 s。主动制动须在 0.9 s 内达到阈值，满速断流须在 0.9～1.5 s 间达到。还会注入未知关节目标、停用机械臂控制器，确认错误层级和组合中止。

| 症状 | 检查顺序 |
| --- | --- |
| 无控制器或 inactive | 核对域、分区和物理步进，查管理器服务、安装后的 YAML、插件类型、接口名称、认领与 spawner 日志。 |
| 有速度消息但车不走 | 查 TwistStamped、订阅者与 remap、仿真时间戳、超时、限速输出、轮速与轮地接触。 |
| 关节或 TF 重复 | 查是否同时启动展示、TF Demo、原关节桥或第二个管理器。 |
| Action 不成功 | 先看本地校验和 Goal 接受结果，再查路径与到位误差、取消、堵转及反馈时间。 |
| 右指只在 TF 中运动 | 对比两个实际 Link 和关节位置，检查插件、腕部姿态及端点接触。 |

按下列顺序阅读，每次只改一项，重新构建并重启空场。完成实验后恢复原值再跑验收。

1. [simulation.launch.py](../ros2_ws/src/embodied_simulation/launch/simulation.launch.py) 切换 use_control，查 /joint_states 来源，理解模式互斥。
2. [ros2_control.xacro](../ros2_ws/src/embodied_control/urdf/ros2_control.xacro) 将增益从 0.3 降到 0.25，对照到位时间，观察误差如何影响伺服速度。
3. [controllers.yaml](../ros2_ws/src/embodied_control/config/controllers.yaml) 将 publish_rate 改为 25，比较 /odom 与 /joint_states 时间戳间隔，区分发布和控制频率。
4. [manager.py](../ros2_ws/src/embodied_control/embodied_control/manager.py) 配合 paused:=true 观察控制器先激活再暂停，理解切换对步进的依赖。
5. [client.py](../ros2_ws/src/embodied_control/embodied_control/client.py) 对照 drive 的 drop 两种取值，观察超时如何改变停车时刻。
6. [demo.py](../ros2_ws/src/embodied_control/embodied_control/demo.py) 将 gripper 演示的 0.06 改为 0.04，查看每指约 20 mm 的物理行程。
7. [test_control.py](../ros2_ws/src/embodied_simulation/test/test_control.py) 把单轴增量从 0.15 改为 0.10 rad，观察 tool0 绕基座转动的幅度。

Jazzy 参考资料包括 [Gazebo 插件](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)、[管理器与 spawner](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html)、[关节广播器](https://control.ros.org/jazzy/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html)、[差速控制器](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)、[轨迹控制器](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)和[平行夹爪控制器](https://control.ros.org/jazzy/doc/ros2_controllers/parallel_gripper_controller/doc/userdoc.html)。
