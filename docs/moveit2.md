# MoveIt 2 空场实验

> 本文记录 Task 10 的空场配置。带桌面、托盘和试验障碍的受管入口见 [Task 11](planning_scene.md)。只有该入口开放场景应用服务，并拒绝预设与夹爪直通动作。


本实验只控制独立 `empty_world` 中停稳的 EmbodiedBot。输入六个关节角（rad）或 `arm_base_link` 下夹持中心的完整位姿（m，四元数 xyzw）。先观察预览，再决定是否执行。所有运动均为空载仿真。`manipulation_lab`、桌面、托盘、可抓物和携物碰撞不在这里的规划场景中。

## 按终端操作

从仓库根目录操作。A 启动整机，B 发请求，C 观察或撤销许可。请用干净的 Bash 和系统 Python。先在 A 检查依赖并构建。已有本地依赖按 `scripts/workspace.sh` 的顺序加载，Jazzy 在前，项目本地依赖居中，当前 install 最后。

```bash
scripts/setup_env.sh
# 只在上一步报告缺少依赖且允许安装时执行 scripts/setup_env.sh --install
scripts/build.sh
```

A、B、C 各自执行以下准备步骤。三者用同一组值。域号 107 仅作示例，选定空闲域后再启动。不要在这个域另开仿真或测试。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=107 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="embodied_moveit_${UID}_${ROS_DOMAIN_ID}"
ros2 pkg prefix embodied_moveit_config
ros2 pkg prefix moveit_ros_move_group
```

A 在启动前独自检查。前面两条列举命令应无输出，发现其他实例就更换域和分区。下面仅启动 RViz 窗口，Gazebo 物理服务在后台运行。无 GUI 时去掉 `use_rviz:=true`，需要 Gazebo 窗口另加 `gui:=true`。

```bash
ros2 node list --no-daemon --spin-time 3
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=empty_world use_sensors:=false use_moveit:=true use_rviz:=true
```

B 等待 A 报告 `监控正常 ok`，检查 `EmbodiedBotSim` 唯一且 active、四个控制器 active、`enabled=false`、`base_stopped=true`、`IDLE`、`DISABLED` 和有效 TF。检查失败就暂停操作。新规划 CLI 最多等 6 单调秒获取接入后连续 0.5 仿真秒的可规划停车状态。服务端按实际时钟、状态、TF 和服务就绪性判断，启动后不靠睡眠计时。

```bash
ros2 control list_hardware_components
ros2 control list_controllers
ros2 action list -t
ros2 param get /move_group allow_trajectory_execution
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
ros2 run embodied_tools arm_state
```

### B 推荐使用同一会话

如果 WSL 下每次开一个新的 ROS 进程都会遇到反馈断档，可在 B 保持一个客户端。会话和下面的单条命令使用相同的请求逻辑、动作接口和服务端校验。任选一种操作方式，分别从零位开始。

```bash
ros2 run embodied_tools arm_plan session
```

在 `arm_plan>` 提示符后逐条输入。第一轮先预览关节路径。

```text
joint --angles 0 -0.55 0.82 0 -0.58 0
inspect
```

看清轨迹后输入 `enable`。看到“已启用”后，输入 `execute` 加一个空格，粘贴刚才输出的 32 位编号再回车。等 `status=4`、`controller_code=0` 和 `stop_confirmed=true`，输入 `disable`。第二轮再输入以下两行，按同样步骤执行新编号。

```text
pose 0.358192803 0 0.25690904 0 0.30029318 0 0.95384695
inspect
```

最后输入 `disable`，确认撤销后再输入 `quit`。本地会话没有默认执行目标。会话退出、关闭终端均不等同于撤销许可。运动时可以在命令末尾添加 `--cancel-after 0.6`，也可在 C 撤销许可。

### B 分开运行各条命令

**B 先只规划关节目标**。启动时 q 约为全零。轨迹与诊断写到话题和标准错误，标准输出只给编号，方便用命令替换保存。`inspect` 会重新发送预览，便于后打开的 RViz 订阅，不延长有效期。

```bash
J=$(ros2 run embodied_tools arm_plan joint --angles 0 -0.55 0.82 0 -0.58 0) && echo "$J"
ros2 run embodied_tools arm_plan inspect
```

**B 确认目标是收纳位后显式启用并执行**。只在服务返回 `success=True` 且预览 ID 一致时继续。等 `status=4`、`controller_code=0`、`stop_confirmed=true`，重新查询实际 TCP。许可和发令是两个独立操作。

```bash
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools arm_plan execute "$J"
ros2 run embodied_tools arm_state
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
```

**B 再给 TCP 目标**。从收纳位到观察位。前 3 项为米，后 4 项为 x、y、z、w。核对 `goal`、`target`、`end` 与编号后再执行后半段。`actual` 是新鲜实测关节的 FK，`tcp_error` 是相对于原始请求的 mm 和度，`tf_error` 是同戳 TF 对照。

```bash
P=$(ros2 run embodied_tools arm_plan pose 0.358192803 0 0.25690904 0 0.30029318 0 0.95384695) && echo "$P"
ros2 run embodied_tools arm_plan inspect
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools arm_plan execute "$P"
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
```

**C 观察与撤销**。可分别在不同终端运行观察命令。`Ctrl+C` 只退出观察命令。要中止运动，使用第三行或后文的定向取消，等待 B 的停止确认。客户端断开本身没有停车语义。

```bash
ros2 run embodied_tools arm_state --watch
ros2 topic echo /arm_controller/follow_joint_trajectory/_action/status
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
```

**退出与重启**。先撤销许可并等到 IDLE、关节停稳，再关闭 RViz，选择 Discard 放弃本次临时布局。在 A 按 Ctrl+C，确认本域节点和分区退出。重启重复 A 的检查和启动，旧 ID 不再有效。时间重置后重启整套受控仿真，不接续旧任务。若 `STOP_UNCONFIRMED`，保持禁用，检查最后一条控制器 UUID 与新鲜反馈，停止自己的隔离实例，禁止重发或自动回零。

![RViz 实测，半透明紫色预览接近目标轴，蓝色反馈臂仍在零位](moveit_preview.png)

截图的只读目标为 `joint --angles 1.3 -0.55 0.82 0 -0.58 0`。紫色 Preview only 使用每点 0.05 s 的显示设置，逐帧播放并循环，避免本机默认 3x 跳过中间帧。蓝色 EmbodiedBot 来自实测 TF。TCP goal 是独立目标轴。播放速度受帧率影响，以消息时间为准。RViz 可保留最后一条动画，即使计划已失效。只有服务端 `inspect` 能确认当前计划。

## 从目标到实测反馈

场景仍是固定底盘空场。B 表示臂基座，F 表示求解器末端，C 表示两内垫中心。下图上半部完全只读。只有编号经过第二次请求并获准后，才会进入下半部。

```mermaid
flowchart TD
  Q[关节目标 rad] --> N[按名称排序和限位]
  C[TCP 目标 m 和 xyzw] --> F[工具逆变换至 tool0]
  F --> IK[KDL 用当前关节作种子]
  IK --> N
  N --> P[FK 回代与整机碰撞检查]
  P --> O[OMPL RRTConnect 几何路径]
  O --> T[受管端五次定时与路径复验]
  T --> H[服务端暂存一次性计划]
  H --> V[只读预览 DisplayTrajectory 和 TCP 目标]
  H --> G{显式执行该 ID 且有许可}
  G -->|通过| R[互斥占槽与起点场景复查]
  G -->|拒绝| X[不发令]
  R -->|相同轨迹| A[arm_controller]
  A --> J[Gazebo 关节反馈与稳定窗口]
  J --> D[FK 与同戳 TF 校验]
  J --> L[集成测试独立对照指垫几何]
```

本仓库没有独立的 `embodied_manipulation`。规划客户端和一次性计划留在已有 `embodied_tools/robot_api`，与预设和夹爪共享执行槽。`embodied_moveit_config` 只安装配置和启动入口。所有型号和尺寸来自原受控 Xacro。`use_moveit` 默认关闭，打开时启用 Task 09 的 `arm_lab` 工具帧和默认出生点，只接受受控仿真空场。`use_sensors:=false` 关闭传感器数据流，保留机身、传感器和夹爪碰撞几何。

|对象|实际映射与职责|
|---|---|
|坐标树|`odom → base_footprint → base_link → arm_base_link`。URDF 根与规划参考帧均为 `base_footprint`。RViz 固定帧为 `odom`，不添加 world 静态边或浮动底盘。|
|SRDF|`arm` 是 B=`arm_base_link` 到 F=`tool0` 的串联链。法兰固定在 `arm_link_6` 上。`gripper` 连接 `hand` 组，C=`grasp_frame`。|
|臂组和控制器顺序|`arm_joint_1, arm_joint_2, arm_joint_3, arm_joint_4, arm_joint_5, arm_joint_6`。均有限位，按名称映射。|
|组外状态|四轮连续关节按最短角差比较。`left_finger_joint` 主动、`right_finger_joint` 以 1 倍 mimic，开口为两者位置之和。当前 12 关节都需有效，两指随动不改变中心。|
|规划服务|`/compute_ik`、`/plan_kinematic_path`、`/check_state_validity`、`/get_planning_scene`。KDL 求关节解，OMPL 搜索避开自碰撞的关节路径。|
|只读入口|`/robot/plan_arm`（`embodied_interfaces/action/PlanArm`）操作 joint、pose、inspect。`/robot/preview` 为 DisplayTrajectory，`/robot/tcp_goal` 为 PoseStamped。|
|应用许可与执行|`/robot/set_enabled`（SetBool）和 `/robot/execute_plan`（ExecutePlan，输入仅 plan_id）。与 `/robot/move_to_preset`、`/robot/set_gripper_width` 互斥。|
|唯一臂执行出口|`robot_api → /arm_controller/follow_joint_trajectory`，类型 `control_msgs/action/FollowJointTrajectory`，位置指令，实测位置与速度反馈。夹爪另走 `/gripper_controller/gripper_cmd`。|

`move_group` 从既有 RSP 的持久化 `/robot_description` 读模型，发布 `/robot_description_semantic` 供 RViz 使用。规划客户端从同一描述解析几何。实测 `allow_trajectory_execution=false`，移除 MoveAction、ExecuteTrajectory 等执行能力，无 `/execute_trajectory`，没有建立 MoveIt 控制器映射。这里的保护只覆盖受管应用入口。具备同域访问权的外部程序仍能直接调用原生控制器或发布场景，应保持域和分区独占。

### 关节、TCP 与逆解

下表用 B 系、m、xyzw，角度用 rad。Z 为上电零位，S、O、P 是 Task 09 的三个姿态。SRDF 还保留原 `ready`，一致性测试对照 `preset.py`。小数仅为便于抄写，自动测试取未舍入的 FK。

|代号|关节目标 q|TCP xyz|TCP xyzw|
|---|---|---|---|
|Z|0, 0, 0, 0, 0, 0|0.387500, 0, 0.350000|0, 0, 0, 1|
|S stowed|0, −0.55, 0.82, 0, −0.58, 0|0.267065211, 0, 0.310062360|0, −0.154380099, 0, 0.988011531|
|O observe|0, 0, 0, 0, 0.61, 0|0.358192803, 0, 0.256909038|0, 0.30029318, 0, 0.95384695|
|P pre_grasp|0, 0.95, −1.63, 0, 1.25, 0|0.474445871, 0, 0.320124840|0, 0.28115745, 0, 0.95966165|

`T_A_B` 把 B 中的点变换到 A。FK 用 `T_B_C = T_B_F @ T_F_C`。IK 先算 `T_B_F_goal = T_B_C_goal @ inverse(T_F_C)`。F 到 C 沿工具自身 X 轴前移 0.0775 m，旋转为单位阵。以 O 为例，绕 B 的 Y 轴转 0.61 rad 后，偏移约为 (0.06352, 0, −0.04440) m。直接从 B 的 x 减 0.0775 会错开超过 4 cm。单轴角度 θ 转成四元数时，用单位轴乘 sin(θ/2) 作前三项，末项为 cos(θ/2)，角度制先乘 π/180。

PoseStamped 只收 B 系，零戳绑定本次快照，非零戳允许过去 250 ms 至未来 50 ms。拒绝非有限量和模长偏离 1 超过 0.001 的四元数。Task 09 FK 与同一源戳 TF 交叉检查，允许向前查找最近 120 ms 内有 TF 的观测，起点仍取最新完整关节。KDL 配置超时 0.10 s、搜索步长 0.005，IK 服务请求预算 1 s，选择当前实测种子返回的合法候选。无候选只说明这次搜索没有成功。候选、实际规划终点、反馈终点分别重新做 FK。位置误差为欧氏距离，方向误差为 `2 acos(min(1, |q₁·q₂|))`，先归一化再转成度。

### 路径、时间和运动许可

固定底盘下以 rad、s 为单位。OMPL 使用 `ompl_interface/OMPLPlanner` 和 `arm[RRTConnect]`，range 0.25，最长有效段比例 0.002，预算 2 s、两次尝试、目标约束每轴 ±0.00001 rad。每次创建新请求。OMPL 输出几何折线，`Geometry.retime` 在发布前完成定时。以 J 为例，第三轴约移动 0.82 rad，速度上限 1.2 × 0.45 = 0.54 rad/s，仅速度约束就要求 2.847 s，加首点 0.25 s 后约 3.097 s。

- 六轴速度继承 URDF (1.5, 1.2, 1.2, 1.5, 1.5, 2.0) rad/s，缩放 0.45。URDF 未给加速度，空载仿真采用 2 rad/s²，对应 0.6～1 s 达到原限速，再缩放 0.50。没有真机力矩或负载依据。
- 只合并同向共线点。每段五次进度 `10u³−15u⁴+6u⁵`，端点静止。速度峰值 `1.875|Δq|/T`，加速度峰值 `10|Δq|/(√3 T²)`。各轴取最严时间，最短 0.25 s，每隔至多 50 ms 解析采样位置、速度、加速度，供 JTC 五次插值。校验时限 15 s，检查字段、端点、单调时间、相邻差分和导数。
- 首点取规划时实测位置，时间 0.25 s，避免直接跳变。发送前实测与快照、首点各轴均须相差 ≤0.005 rad，速度 ≤0.02 rad/s。按零初始加速度五次插值估计，位差项峰值 ≤0.462 rad/s²，初速项上界 4 × 0.02 / 0.25 = 0.32 rad/s²。此估算依赖静止和反馈新鲜，不能代替跟踪监控。
- 检查起点、候选、终点和全路径。最大单轴采样间隔 0.025 rad，最多 600 点。空组 GetStateValidity 检查整机。SRDF 仅排除臂链与安装面、相机与雷达安装面、指根和完全闭合两指共 13 对。实测场景矩阵与之相符，非相邻碰撞负例见 E3。对移动臂及双指的定向碰撞盒（圆柱取外接盒）另要求离地 ≥20 mm，实测最小 205 mm。离散采样无法证明连续无碰撞。
- 一次只保存最新计划，单调时钟有效 120 s，供观察和切换终端，`plan_ttl_s` 上限 300 s。执行前复查碰撞矩阵、附着物、世界几何、模型、关节、手指每侧 0.5 mm、车轮各 0.02 rad 及里程计变化。里程计使用平面坐标 m 与方向四元数 z 的联合差范数 ≤0.005。规划超时 12 单调秒。新规划、取消、禁用、时钟回跳、相关配置变更、其他运动接单、过期、消费或重启都会作废旧编号。首次启用保留预览。
- 预设仍限于已验证折线。IK 后可能看到 `UNSUPPORTED_START`，可在 MoveIt 模式下重新规划并受管执行到已知姿态。执行会逐字段比较发送前轨迹与预览副本，不重新调用规划器。启动后有问题先禁用，避免直接向底层发令。
- 沿用 [Task 09](arm_kinematics.md) 的停车与停稳标准。底盘连续 0.5 仿真秒线速 <0.02 m/s、角速 <0.05 rad/s、各轮 ≤0.1 rad/s。JTC 路径容差 0.12 rad，终点 0.03 rad，目标时间容差 1 s。控制器成功后还需新样本稳定 ≥0.25 仿真秒、间隔 ≤0.16 s、各轴 ≤0.05 rad/s、误差相对**实际轨迹终点** ≤0.03 rad。几何校验沿用 5 mm 和 1°，TCP 误差相对**原始位姿**。
- 单线程异步处理，发现与接单各 2 s、执行 20 s、停止 3 s，均为单调时钟。故障锁存首因，只取消本任务 UUID。控制器终态后重新累计稳定窗口，暂停的重复时间戳无效。迟到目标仍会被清理，停止证据不完整就保留锁。

## 五个可复现实验

都在前文独占空场中做。B 使用 `arm_plan`，C 观察 Action 状态。初始状态不符合时，可重启空场，按前文显式许可和编号执行准备动作。每次执行完必须确认停止。以下各实验均可独立安排，不要将所有命令一次粘贴执行。

### E1 只看不动

从 Z、禁用状态开始。C 先运行前文的控制器状态监听。B 执行以下命令。

```bash
J=$(ros2 run embodied_tools arm_plan joint --preset stowed) && echo "$J"
ros2 run embodied_tools arm_plan inspect
ros2 run embodied_tools arm_plan execute "$J"
ros2 run embodied_tools arm_state
```

预期最后的执行请求被拒。实测 58 点、3.097 s，inspect 得到同一 ID，六轴约为零，控制器新增目标 UUID 为 0。`Bench.preview_checks` 提前订阅可靠、持久的下游状态，比较每次请求前后的 UUID 集合，启用后执行同一 J 才新增 1 个。重复消费被拒。RViz 图中另用转腰 1.3 rad 的目标提高对比度。

### E2 同一个 P，两种输入

从 O、禁用状态开始。用前文 B 的位姿步骤可准备 O。保持开口约 0，依次比较两份摘要，不执行。第二次预览会替代第一次。

```bash
ros2 run embodied_tools arm_plan joint --preset pre_grasp
ros2 run embodied_tools arm_plan pose 0.474445871 0 0.320124840 0 0.28115745 0 0.95966165
```

关节输入固定 q₂、q₃、q₅ 为 0.95、−1.63、1.25，实测 115 点、5.910 s。O 起步的位姿请求 T4 得到 0.88692、−1.51084、1.19393，106 点、5.496 s。腕部也可能换支。两份 TCP 接近，路径、关节角和时间均可不同。表中位姿请求只给 xyz 和 xyzw，关节角仅用于离线生成目标。

### E3 固定位置，只改方向

从 Z、禁用状态开始。O 的姿态右乘绕工具自身 X 轴 +0.30 rad 的旋转，位置不变。观察 `ik_code` 和 `end_error`。

```bash
ros2 run embodied_tools arm_plan pose 0.358192803 0 0.256909038 0 0.30029318 0 0.95384695
ros2 run embodied_tools arm_plan pose 0.358192803 0 0.256909038 0.142541107 0.296921207 -0.044875251 0.943136279
```

实测旋转后 IK 成功，q₅≈0.61、q₆≈0.30，39 点，终点误差 0.004338 mm / 0.001222°。这次能转动，其他朝向还会改变法兰位置、腕部限位和碰撞条件。自动负例把 x 改成 4 m 得到 −31，对未知帧返回 INVALID_FRAME。只读关节负例 [−0.96, −0.88, 1.55, 0.85, −0.47, −0.02] 检出臂节 4/1、5/1、4/2 碰撞。全零、超限分别返回 ALREADY_THERE 和 JOINT_LIMIT。以上均无下游新目标。

### E4 起点变化

从 S 开始，B 先预览 O，再让旧预设接口到达 O。这里有一次真实运动。观察旧预设返回与控制器 UUID。

```bash
OLD=$(ros2 run embodied_tools arm_plan joint --preset observe) && echo "$OLD"
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client observe
ros2 run embodied_tools arm_plan execute "$OLD"
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
```

`RobotApi.reserve` 在预设接单时作废预览。实测旧请求在运动期间被 BUSY 拒绝，预设停稳后再试得到 UNKNOWN_OR_EXPIRED_PLAN，均未产生额外控制器目标。另在规划过程中立即取消对应 Action，终态 5，inspect 得到 NO_PLAN。

### E5 两种中途停止

从 P、禁用开始，第一轮到 S，在 MOVING 后 0.6 单调秒请求取消。先确认 `stop_confirmed=true`、IDLE 和禁用，再为下一轮重新规划。C 提前准备撤销命令，在 B 第二轮进入 MOVING 后执行。

```bash
# B 第一轮
CANCEL=$(ros2 run embodied_tools arm_plan joint --preset stowed) && echo "$CANCEL"
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools arm_plan execute "$CANCEL" --cancel-after 0.6
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once

# B 第二轮
STOP=$(ros2 run embodied_tools arm_plan joint --preset observe) && echo "$STOP"
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools arm_plan execute "$STOP"

# C 第二轮运动中
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
```

自动测试以实测任一轴速度 >0.15 rad/s 为触发条件。表中下游时间从服务端锁存首因起算，单位单调 ms。客户端时间从发起取消或禁用起算。终态到确认按服务端日志时间差估计，含稳定采样和调度延时，不能当作机械制动耗时。

|操作与 ID 前缀|客户端应答 ms|下游取消接受 ms|下游终态 5 ms|稳定窗口 仿真 s|终态至停止确认约 ms|客户端拿到最终结果 ms|
|---|---:|---:|---:|---:|---:|---|
|主动取消 33cd14|2.36|34.6|59.8|0.280|350|412.31，5 CANCELED|
|撤销许可 312951|2.09|29.8|55.0|0.280|300|356.76，6 DISABLED|

两次均为 `stop_confirmed=true`，运动中预设和夹爪均被拒绝，停稳后旧计划不能复用。控制器已终止并不代表机械臂已稳定。

## 逐次实测

这是一次完整的无图形回归，使用本机独立的 Gazebo Harmonic 空场。J 之后由旧预设 S→O 准备，随后每个 T 单独从最新实测起点算 IK 和路径。起点代号表示实际 TCP 所在姿态，具体关节支路见前一行的解，T1 初始 q 为 (0,0,0,0,0.61,0)。控制器列为 Action 状态/错误码。规划列是 MoveIt 返回的算法耗时，预计是最后一点的相对时间，实测是发送至稳定样本的仿真秒，墙时是客户端请求至返回的单调秒。底盘列为各次执行中相对初始 Gazebo 世界位置的最大采样偏移。

|编号 · ID 前缀|起止|IK|规划 ms|点数|预计 s|实测 s|墙时 s|控制器|最大关节误差 rad|TCP mm|TCP °|底盘 mm|结果|
|---|---|---|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|---|
|J · 5c1d18|Z→S|—|14.58|58|3.097|4.423|4.505|4/0|8.98e-12|0.002880|0.000877|0.0000|PASS|
|T1 · 8b435f|O→S|1|18.16|68|3.556|3.934|4.018|4/0|8.86e-11|0.005391|0.001155|0.0000|PASS|
|T2 · 2e4959|S→P|1|25.47|163|8.345|9.012|9.149|4/0|1.84e-11|0.008489|0.001328|0.0000|PASS|
|T3 · 69086f|P→O|1|17.67|106|5.497|5.809|5.881|4/0|2.18e-10|0.004812|0.000900|0.0000|PASS|
|T4 · cf525b|O→P|1|17.51|106|5.496|6.204|6.281|4/0|1.84e-11|0.006361|0.000719|0.0000|PASS|
|T5 · 365fb5|P→S|1|21.26|163|8.343|8.690|8.796|4/0|3.14e-11|0.004440|0.000619|0.0000|PASS|
|T6 · a9e3ba|S→O|1|16.96|68|3.556|4.254|4.453|4/0|6.82e-12|0.004730|0.001134|0.0000|PASS|
|T7 · e22a8a|O→S|1|17.58|68|3.556|3.925|4.018|4/0|8.82e-11|0.002737|0.000600|0.0000|PASS|
|T8 · 3ae16c|S→O|1|19.64|68|3.556|3.914|4.007|4/0|1.55e-10|0.003122|0.000855|0.0000|PASS|
|T9 · 8f72cc|O→P|1|21.18|106|5.496|6.118|6.217|4/0|1.84e-11|0.006476|0.001327|0.0000|PASS|

**交叉检查**使用同一批请求。前三个误差列均为 mm / °，目标均为原始请求。Gazebo 的 SceneBroadcaster 提供机身、指节和腕部实测位姿，独立从转换后的 SDF 碰撞体取左右指垫内侧中心的平均位置，用腕部确定方向。Δt 是 Gazebo 与关节反馈的绝对时间差，要求 ≤10 ms。表中 q 为发给 OMPL 的角度，终点允许在目标约束内微调。

|编号|关节目标或 IK 解 rad|候选 FK|轨迹终点 FK|Gazebo 指垫与腕部|Δt ms|
|---|---|---:|---:|---:|---:|
|J|0, -0.55000, 0.82000, 0, -0.58000, 0|—|0.002880 / 0.000877|0.002147 / 0.000938|8|
|T1|0, -0.55000, 0.82000, 0, -0.58000, 0|0.000006 / 0.000000|0.005391 / 0.001155|0.004607 / 0.001171|4|
|T2|0, 0.88712, -1.51123, 0, 1.19411, 0|0.002296 / 0.000000|0.008489 / 0.001328|0.007548 / 0.001267|8|
|T3|0, 0, 0, 0, 0.61000, 0|0.000132 / 0.000066|0.004812 / 0.000900|0.004461 / 0.000893|7|
|T4|0, 0.88692, -1.51084, 0, 1.19393, 0|0.004724 / 0.000005|0.006361 / 0.000719|0.005582 / 0.000735|7|
|T5|0, -0.55000, 0.82000, 0, -0.58000, 0|0.000019 / 0.000000|0.004440 / 0.000619|0.005610 / 0.000524|1|
|T6|0, 0, 0, 0, 0.61000, 0|0.000012 / 0.000011|0.004730 / 0.001134|0.005416 / 0.001140|4|
|T7|0, -0.55000, 0.82000, 0, -0.58000, 0|0.000006 / 0.000002|0.002737 / 0.000600|0.002385 / 0.000615|1|
|T8|0, 0, 0, 0, 0.61000, 0|0.000005 / 0.000004|0.003122 / 0.000855|0.002744 / 0.000845|4|
|T9|0, 0.88692, -1.51084, 0, 1.19393, 0|0.004724 / 0.000036|0.006476 / 0.001327|0.006874 / 0.001308|8|

T1 的 B 系目标为 (0.267065211, 0, 0.310062360)，实测 (0.267066518, 0.000000862, 0.310057201) m。目标 xyzw=(0, −0.154380099, 0, 0.988011531)，实测 (−0.000002704, −0.154370545, 0.000000911, 0.988013024)。先验证求解器的答案，再验证带时间轨迹的末点，最后等控制器返回成功和实测到位。三个阶段的误差不要求完全相同。

- 关节请求 1/1。九次位姿请求分别为 S、O、P 各 3 次，IK、OMPL、同轨迹下发、控制器成功、稳定到位、TF 与独立几何通过数均为 9/9。表内首次请求全部成功，无重试。准备动作、停止实验、零运动、负例和另一轮独立回归均未计入。
- 仅统计 T1～T9，按均值 / 最大值列出。规划 19.49 / 25.47 ms，各次最大关节误差 7.14e−11 / 2.18e−10 rad。候选 FK 位置 0.001325 / 0.004724 mm，角度 0.000014 / 0.000066°。规划终点与实测 FK 在六位小数下均为 0.005173 / 0.008489 mm 和 0.000960 / 0.001328°。同戳 TF 对 FK 最大偏差 3.33e−8 mm，角差为 0。
- 指垫独立测量为 0.005025 / 0.007548 mm 和 0.000944 / 0.001308°。底盘位置偏移在本批次采样中为 0。完美接近设定值与空载仿真位置接口有关，不能推算真机精度。随机求解、调度和仿真实时因子都会改变后续数值。

## 环境与回归

本机 Ubuntu 24.04.4 WSL2，系统 Python 3.12.3，ROS 2 Jazzy 在 `/opt/ros/jazzy`，Gazebo Harmonic Sim 8.15.0，项目本地 gz_ros2_control 1.2.20，JointTrajectoryController 4.43.1，MoveIt 2.12.4，moveit_msgs 2.6.0，OMPL 1.7.0，RViz 14.1.24。无 GUI 运行自动测试，GUI 另在 WSLg 测试。依赖在各包 package.xml，未改全局环境。

|检查|实测|
|---|---|
|原代码基线|原 7 包构建成功。首次全测 111 条记录中 2 条失败，CTest 与 xUnit 对应同一 `test_controlled_api`。预设 ready 在取消前先触发 BASE_MOVING，稳定 0.280 s 后返回中止。其余组和 4 项心跳通过。未改动的基线副本单独复跑 robot_api 组，2/2 通过，未复现首次失败。|
|交接|`/clock` 为 clock_bridge，`/joint_states` 为 joint_state_broadcaster，`/odom` 为 base_controller。`/tf` 为 base_controller 与 robot_state_publisher，`/tf_static`、`/robot_description` 各一个 RSP，节点用仿真时间。`EmbodiedBotSim` 一套，arm_controller、base_controller、gripper_controller 与 joint_state_broadcaster 都 active。|
|Task 09 实测|只读 Z 为 (0.3875,0,0.35) m，FK/TF 一致。原 preset_client stowed 返回 4/OK、稳定 0.280 仿真秒，停稳确认通过。|
|集成排错|TF 有时落后最新关节，改为近时同戳配对。相同场景的 CDR 对齐字节会不同，现比较结构化字段。Jazzy 2.12.4 退出阶段曾在回调组析构时崩溃，现仅对 move_group 子进程预加载本机能力库，复测正常退出。|
|额外 CLI 复测|与整套监控测试并行时，收纳成功后有三次 O 规划因 BASE_MOVING 拒绝，观察到一次状态间隔 361 ms，轮速和里程计速度为零。加入规划前等待后能生成预览，随后执行端仍因停车窗口不满足而拒绝，下游未收到该计划。此项另行记录，未纳入上表独立测试。|

**额外调试与复测**。下面的失败均在表外单独记录。暂时断档并不能证明底盘真的在移动，也不能据此假设安全。

- 初次工作区全测出现两个失败用例。CTest 和 xUnit 各记录一次，因此 124 条中有 4 条失败。旧预设取消先收到 BASE_MOVING，第一次按组复测仍出现，随后原参数单跑 robot_api 组通过。传感器组的 manipulation_lab 在退出时 Gazebo 未响应 SIGINT 和 SIGTERM，被升级为 SIGKILL，独立复跑两个场景均通过。分组复测后汇总 116 条、0 失败，选跑会覆盖部分 CTest 记录。
- 在 WSL 新客户端反复接入时，有一次参数服务发现超时，另见 NO_PLAN、DATA_STALE、BASE_MOVING、DISABLED。记录到关节和时钟接收间隔超过 330 ms，应用状态也出现断档。一次关节任务因停车证据失效取消。另一轮控制器报告 −4，日志中位置偏差为 0.147791 rad，大于原有的 0.12 rad 路径阈值。两次均停止确认。尝试调整当前进程的 DDS 发布模式后仍遇拒绝，未把该设置写入项目。
- 增加同一节点会话、提前建立连接并等待新停车窗口。首次会话调试也出现过状态过期和前述 −4。退出后，在干净的独立域以默认仿真速度复跑完整交互，J 编号前缀 `7e5767`、O 编号前缀 `621163`，均按原编号执行、控制器 4/0，位置误差 0.003330 和 0.001810 mm，方向误差 0.000845 和 0.000808°。每轮都显式禁用。该复测未证明所有调度断档已经消除。不要同时启动其他仿真、改变容差或自动重试。

**最终复测**。增加会话命令测试后重新运行 setup_env、build、test。8 包构建成功，4 项跨语言心跳通过。最后一次 `scripts/test.sh` 的旧版取消、MoveIt、机械臂和室内场景均通过，实验室被动仿真 `test_scene[manipulation_lab]` 的重置服务在 4 s 内未返回成功应答，CTest 和 xUnit 计为 2 条失败。该次日志同时出现 clock_reset 和 ready, initial=False，说明重置与实体重建已经发生。未修改应答断言，单独复跑 `embodied_bringup` 全部 5 组通过，随后 `colcon test-result --verbose` 为 125 条、0 错误、0 失败、0 跳过。此为分包复测后的合计。远端 CI 未运行。

退出手工实例后从根目录运行。第一条覆盖全部回归。要保留逐次 JSON，可用第二组命令单跑规划相关测试，推荐从独立干净的终端开始。

```bash
scripts/test.sh

source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
/usr/bin/python3 -m pytest -q -s \
  ros2_ws/src/embodied_bringup/test/test_planned_path.py \
  ros2_ws/src/embodied_bringup/test/test_moveit.py
```

`test_planned_path.py` 用纯模型、消息和内存替身验证逆变换、时间倒序、输入错误、起点、过期与迟到接单。`embodied_tools/test/test_robot_api.py` 在独立域使用专用话题注入反馈失效、时钟中断和回跳。`test_moveit.py` 以真实 Gazebo 测运动、互斥、负例和两种停止。它会创建独立域和随机分区，日志中 `preview`、`measured`、`stop` 分别为规划、到位和停止证据。pytest 的临时目录下 `test_moveit0/moveit.log` 包含每个计划的实际下游 UUID 和终态。可用 `PYTEST_ADDOPTS=-s scripts/test.sh` 在 `ros2_ws/log/latest_test/embodied_bringup/stdout_stderr.log` 留下同类记录。

### 验收索引

下表指本机验证。规划、控制器执行、TCP 到位、RViz 分开计。日志路径为运行时生成，复现实验无需下载 bag。

|编号|状态|证据与边界|
|---|---|---|
|A01|PASS|上方基线、版本、控制器及 Task 09 交接记录，保留首测失败。|
|A02|PASS|install 启动，`test_semantics` 按 URDF 关节链校验 SRDF 组和命名姿态。|
|A03|PASS|单源检查、`Trial.ready(enable=False)`、上电零位与控制器状态。|
|A04|PASS|moveit.log 的 KDL 和 geometric::RRTConnect，E3 三对碰撞。|
|A05|PASS|E1～E3，规划前后下游 UUID 集合不变，JTC 收件总数与授权请求相符。|
|A06|PASS|`test_rotated_offset`、候选和终点 FK 表。|
|A07|PASS|`test_trajectory` 和 `Geometry.retime`，全路径有效性与离地检查。|
|A08|PASS|无 GUI 集成测试独立通过，另有 WSLg 预览截图、目标轴与多帧观察。|
|A09|PASS|J 的逐字段比对、真实 Action UUID、4/0、稳定位置及物理对照。|
|A10|PASS|T1～T9 各自重新规划，三个目标各三次到位。|
|A11|PASS|E3 负例，`test_missing_tf_and_changed_preview` 与离线轨迹拒绝。|
|A12|PASS|E4 和执行后重复消费在仿真中拒绝，TTL、修改、回跳在替身中拒绝。|
|A13|PASS|E5、`test_fault_with_late_acceptance` 与独立域 `test_faults`，没有驱动伸臂底盘制造故障。|
|A14|PASS|E5 两条取消链分别记录控制器终态和新鲜停止证据。|
|A15|PASS|Task 09 双场景、监控、TCP 查询与重启已测。原预设取消、传感器退出与重置应答曾失败，分包复测通过。|
|A16|PASS|按终端操作、可重复的测试、数据、排障与源码索引。|

### 源码阅读顺序

下面路径相对 `ros2_ws/src/embodied_tools/embodied_tools/`。先在禁用状态下改输入并观察，调整限值后须重跑测试。

1. `arm_plan.py → request` 组装 JointState 或 PoseStamped，试换 `--frame` 看错误返回。
2. `planning.py → Planner.inverse` 读取实测种子，配合 `planned_path.py → Geometry.flange` 查看一次性工具补偿。KDL 设置见 `embodied_moveit_config/config/kinematics.yaml`。
3. `planning.py → Planner.compute` 传入 OMPL 的时间预算、尝试次数和关节约束，配置文件为 `ompl_planning.yaml`。
4. `planned_path.py → Geometry.retime` 试降低 VELOCITY_SCALE，比较 points、duration_s 与路径采样数。
5. `robot_api.py → RobotApi.reserve` 核对最新 ID、许可与互斥。`plan_ttl_s` 在启动时读取，修改后需重启服务。
6. `preset_task.py → PresetTask.poll_child` 跟踪唯一的下游目标，观察 `--cancel-after` 对反馈和取消时序的影响。
7. `plan_task.py → PlanTask.within_goal` 对比控制器配置中的 goal、轨迹末点和原始 TCP 请求。

## 排障

在 B 中用同一仿真域检查。每次排错都从停车、禁用和新鲜的关节反馈开始。`arm_plan inspect` 不代替重新规划。

|现象|第一条命令|检查与复测|
|---|---|---|
|找不到新包|`ros2 pkg prefix embodied_moveit_config`|应来自本仓库 install。重跑 setup_env、build 并在新终端按顺序 source。|
|缺语义模型|`ros2 topic info /robot_description_semantic -v`|应有 move_group 发布者。检查装入的 SRDF 和 use_moveit，重启再看 Preview only 状态。|
|无运动学插件|`ros2 param get /move_group robot_description_kinematics.arm.kinematics_solver`|应为 KDLKinematicsPlugin。检查 moveit_kinematics 与 kinematics.yaml，重测 O。|
|BASE_MOVING 但车轮静止|`ros2 topic echo /robot/state embodied_interfaces/msg/RobotState`|看 base_stopped、时间戳与原因。停车窗口断档也会触发保护。停掉自己多余的仿真，监控正常且 IDLE 稳定后再手动申请新计划，不要重用旧编号。|
|状态过期或重复源|`ros2 topic info /joint_states -v`|只应有一个 joint_state_broadcaster。关闭另一个发布器，重测 arm_state 和观察窗口。|
|时钟错位|`ros2 param get /move_group use_sim_time`|应为 true。确认 /clock 唯一且推进，重置后重启、重新规划。|
|组或末端不匹配|`cat "$(ros2 pkg prefix --share embodied_moveit_config)/config/embodied_bot.srdf"`|检查 arm、arm_base_link、tool0 和 hand，运行 test_semantics。|
|起点碰撞|`ros2 run embodied_tools arm_state`|对照 q 和 START_COLLISION 接触对。检查几何与出生点，重启空场验证 Z，勿扩大排除表。|
|无有效 IK|`ros2 run embodied_tools arm_plan pose 0.358192803 0 0.256909038 0 0.30029318 0 0.95384695`|先验证 O，再核对原请求的单位、方向、偏移及 ik_code。−31 仅表示本次未找到解。|
|控制器找不到|`ros2 control list_controllers`|要求 arm_controller active，再用 ros2 action list -t 核对 FJT，重测 J。|
|规划成功但没动|`ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once`|禁用时只显示动画。确认 ID、IDLE、许可和停稳，再显式 execute。|
|起点不一致或过期|`ros2 run embodied_tools arm_plan inspect`|NO_PLAN、START_CHANGED、UNKNOWN_OR_EXPIRED_PLAN 等均需重新取样和预览，禁止自动换计划。|
|TCP 固定偏差|`ros2 run tf2_ros tf2_echo tool0 grasp_frame`|应为 (0.0775,0,0) m，单位旋转。检查是否按工具轴且只补偿一次，复测 test_rotated_offset。|
|无预览动画|`ros2 topic info /robot/preview -v`|检查 RViz 的 Trajectory 订阅者和机器人描述，再用 inspect 重播。|
|启动日志两条 ERROR|`ros2 param get /move_group allow_trajectory_execution`|本机为 false。空场无 OctoMap 更新器，MoveIt 控制器列表为空，仍初始化两模块并打印 `No 3D sensor plugin(s) defined for octomap updates`、`No controller_names specified.`。确认返回零控制器、无直接执行 Action、应用侧四个控制器正常。其他错误需单独处理。|

后续场景接入可以复用 URDF、SRDF、规划参数、TCP、执行槽和稳定性验证。Gazebo 所见物体不会自动进入 MoveIt。当前主动拒绝含外部物体、八叉树或附着物的场景，尚无桌面同步、抓取流程或真机执行。
