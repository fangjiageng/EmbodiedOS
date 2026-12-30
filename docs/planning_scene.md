# Task 11 · 让规划器看到实验室

## 从一张桌子看清四份数据

机械臂在 Gazebo 的桌边静止，第一轴从 0 转到 1.2 rad。Gazebo 负责重力与物理接触。MoveIt 根据自己的碰撞世界判断一组关节角是否合法。仅启动世界时，`scene show` 读到 `objects={}`，缺少的正是工作台、托盘、方块和圆柱。这时即使在 Gazebo 里能看见桌子，规划器也没有桌面可以碰撞。受管入口会拒绝生成计划。

```mermaid
flowchart LR
  G[Gazebo Harmonic] -->|运行时 SDF 与同帧位姿| M[robot_api 场景管理]
  M -->|只提交所属物体的差异| S[move_group 权威场景]
  S -->|GetPlanningScene| M
  S -->|监视话题| V[RViz2 观察端]
  S --> O[OMPL 规划]
  O --> T[JTC 时间参数化]
  S -->|完整读回| F[独立 MoveIt FCL 副本]
  T --> F
  F -->|通过后绑定预览| A[robot_api 唯一执行槽]
  A -->|许可和编号复验| J[arm_controller]
  J --> G
  G -->|实测关节与里程计| A
  A -->|预览| V
```

|数据来源|使用者|更新方式|核验命令|
|---|---|---|---|
|Gazebo 世界、碰撞体、机器人与环境位姿|场景管理器|同步时展开运行时 SDF，持续接收一帧中的模型与 Link|`gz service -is /world/manipulation_lab/generate_world_sdf`，`gz topic -e -n 1 -t /world/manipulation_lab/pose/info`|
|RSP 与 joint_state_broadcaster|MoveIt、监控、应用|同一份 URDF、12 个关节、TF 与仿真时间|`ros2 run embodied_tools arm_state`，`ros2 topic info /joint_states`|
|move_group 的 PlanningSceneMonitor|OMPL、状态检查、应用|`/apply_planning_scene` 只在受管实验室开启，`/get_planning_scene` 回读|`ros2 service list \| grep planning_scene`，`ros2 run embodied_tools arm_plan scene show`|
|FCL 一次性副本|路径复算、去桌与携物实验|从完整回包构造，隔离试验仅在内存改副本|`python3 -m pytest -q -s ros2_ws/src/embodied_bringup/test/test_scene_geometry.py`|
|`/monitored_planning_scene`、`/robot/preview`|RViz 自有监视器与动画|显示几何、真实模型、TF 和最后一次预览|`ros2 topic info /monitored_planning_scene -v`，晚加入仍用 `scene show` 对账|
|`PresetTask.dispatch`|唯一受管下游 Action|显式按编号请求，先复验再下发|`ros2 action info /arm_controller/follow_joint_trajectory`，测试同时核对 JTC 收件日志|

本机为 Ubuntu 24.04.4、Python 3.12、ROS 2 Jazzy、Harmonic、MoveIt 2.12.4、moveit_msgs 2.6.0、OMPL 1.7.0、JTC 4.43.1。用 `ros2 interface show moveit_msgs/msg/CollisionObject` 和 `ros2 interface show moveit_msgs/srv/GetPlanningScene` 查本机字段。MoveIt 上游的[监视器数据流](https://moveit.picknik.ai/main/doc/concepts/planning_scene_monitor.html)、[场景差异和附着](https://moveit.picknik.ai/main/doc/examples/planning_scene_ros_api/planning_scene_ros_api_tutorial.html)、[碰撞查询](https://moveit.picknik.ai/main/doc/examples/planning_scene/planning_scene_tutorial.html)和 [OMPL 分辨率](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html)可配合阅读。

## 亲手复现

场景名为 `manipulation_lab`。所有命令从仓库根目录开始，使用已配置 Jazzy、Harmonic 和系统 Python 的终端。先按[环境配置](development.md)准备工具链；`scripts/setup_env.sh` 只检查，缺少依赖时可显式运行 `scripts/setup_env.sh --install`。新增本地检查器随 `embodied_moveit_config` 构建，使用 moveit_core、srdfdom、urdfdom、pybind11_vendor 与 Python 开发头文件。

```bash
scripts/setup_env.sh
scripts/build.sh
```

A 和 B 分别运行同一组环境设置。选本机未占用的非零域和独立分区，以下使用 101。启动之前仅在 A 运行最后两条检查，输出应为空。有其他实例就换一组，两个终端保持一致。不要同时运行下文自动回归。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=101 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=eos11_isolated_101 OPENBLAS_NUM_THREADS=1
ros2 node list --no-daemon --spin-time 2
gz topic -l
```

A 保持前台运行。首次验证可把 `use_rviz` 改为 `false`。实验不依赖深度图，关闭渲染传感器不会改变碰撞模型。启动不自动开爪、回零或使能。

```bash
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab use_moveit:=true use_sensors:=false use_rviz:=true
```

看到 `监控正常 ok` 后，在 B 检查零位、四个 active 控制器及样条类型，然后进入会话。建议保持该进程，减少 DDS 重复发现。

```bash
ros2 run embodied_tools arm_state
ros2 control list_controllers
ros2 param get /arm_controller interpolation_method
ros2 run embodied_tools arm_plan session
```

下面每行在 `arm_plan>` 中单独输入，等上一条返回。`scene show` 只读。`sync` 采用当前物理布局，`clear` 恢复已知无试验块布局。`joint` 只预览，`inspect` 打印尚未消费的同一编号。确认预览正确后，把 `<编号>` 替换成该次成功输出的整行 32 位十六进制 ID，不带尖括号。ID 默认 120 秒失效，取消、撤销许可、实质变化或消费后须重新规划。

```text
scene show
scene sync
scene clear
joint --angles 1.2 0 0 0 0 0
inspect
enable
execute <P0编号>
joint --angles 0 0 0 0 0 0
execute <第一次返回编号>
joint --angles 1.2 0 0 0 0 0
scene detour
execute <切换前未使用的编号>
joint --angles 1.2 0 0 0 0 0
execute <P1编号>
joint --angles 0 0 0 0 0 0
execute <第二次返回编号>
scene blocked
joint --angles 1.2 0 0 0 0 0
disable
scene clear
scene show
quit
```

预期两处拒绝。切换前的编号得到 `REJECTED`，A 有拒绝原因。封堵目标得到 `GOAL_COLLISION`，没有编号。其余如有拒绝先停下核对。`scene wide` 在绕行位置增大试验块。只允许静止时切换，候选障碍与当前姿态相交会返回 `LAYOUT_COLLISION`。取消可用 `execute <编号> --cancel-after 0.6`，或在同环境的 C 终端执行 `ros2 service call /robot/set_enabled std_srvs/srv/SetBool "{data: false}"`。确认 `stop_confirmed` 和 `IDLE` 后再操作。退出时先禁用，关闭 RViz，最后在 A 按 Ctrl+C。不要用旧预设或直接发 JTC 目标回起点。

### 无 GUI 回归与文件

测试自行创建独占仿真，在 101、102 域和随机分区先确认空闲。`EMBODIED_SCENE_EXECUTE=1` 显式选择仿真运动，未设置时直接运行 pytest 会跳过运动测试。工作区完整测试通过 CTest 显式设置该项。仿真运动与故障试验会切换试验块、暂停测试拥有的规划进程、重启和重置测试自己的世界。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
T=ros2_ws/src/embodied_bringup/test
ROS_DOMAIN_ID=100 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF /usr/bin/python3 -m pytest -q -s "$T/test_scene_geometry.py"
EMBODIED_SCENE_EXECUTE=1 SCENE_RESULTS="$PWD/data/runs/task11" /usr/bin/python3 -m pytest -q -s "$T/test_planning_scene.py"
scripts/test.sh
```

`-k comparison` 单独跑 E1～E4，`-k recovery` 跑 E6。E5 在第一个文件中，不启动 Gazebo 或控制器。每个启动实例生成独立的 `scene-*.jsonl.gz`，默认在 pytest 临时目录。`gzip -cd 文件名 | less` 可逐行查看布局、完整带导数预览、实测源时间和 12 关节、接触计数、目标 UUID、停止原因、复算结果与端点误差。`data/runs` 按仓库规则不入 Git。中断的文件只包含已完成的步骤。

## 物体和坐标如何对上

本实验以 W 表示 Gazebo 世界，P 表示 MoveIt 规划帧 `base_footprint`，M 表示模型坐标，C 表示某个碰撞体。机器人以世界位置 (0, 0, 0.003) m、偏航 0 出生。落地后同一条 `Pose_V` 中，机器人模型的世界位姿乘以 `base_footprint` 在模型中的位姿得到 `T_W_P`。不会发布新的 world → odom 或第二个 TF 父节点。

```text
T_P_C = inverse(T_W_P) @ T_W_M @ T_M_link @ T_link_C
```

表中工作台、托盘和物体来自[原世界](../ros2_ws/src/embodied_simulation/worlds/manipulation_lab.sdf)的运行时碰撞 SDF。试验块来自 [obstacle](../ros2_ws/src/embodied_tools/embodied_tools/scene_geometry.py)，创建后也重新读实际 SDF。业务 ID、Gazebo 模型名、MoveIt 对象 ID 三者同名。所有数值为 m、rad，盒子给全长 XYZ，圆柱轴沿局部 Z。环境没有网格缩放。只支持已核对的平坦模型、父级局部位姿和弧度 RPY，嵌套、其他 `relative_to`、网格和未知实体会报错。

|业务 ID|碰撞几何|W 中心、局部原点与方向|
|---|---|---|
|workbench|桌板 0.54×1.10×0.05，四腿各 0.06×0.06×0.27|模型在原点，桌板 (0.65, 0, 0.295)，腿 (0.43 或 0.87, ±0.50, 0.135)，无旋转|
|tray|底板 0.24×0.18×0.01，东西壁各 0.01×0.18×0.04，南北壁各 0.22×0.01×0.04|M 原点 (0.65, 0.32, 0.32)，偏航 0.25，底板局部 z=0.005，壁心 z=0.03，x=±0.115 或 y=±0.085|
|cube|0.06×0.06×0.06，0.12 kg|初始 (0.48, 0.1, 0.375)，落稳 z≈0.349999，实测近零旋转|
|cylinder|半径 0.035，高 0.10，0.12 kg|初始 (0.51, −0.12, 0.395)，落稳 z≈0.369999，实测近零旋转|
|test_obstacle|静态悬置试验块 0.085×0.055×0.10，wide 为 0.10×0.08×0.12|detour 和 wide 在 (0.259818, 0.218799, 0.505)，偏航 0.6。blocked 在 (0.080414, 0.361165, 0.505)，偏航 1.2|
|ground|12×12×0.10，顶部 z=0|轮胎正常支撑。同步核对水平地面，运动连杆沿用距地 20 mm 检查，地面不写入碰撞世界。实验室无其他墙柱|

只有试验块每面向外加 0.006 m，因此标准块在 P 中是 0.097×0.067×0.112。没有缩减机器人，机器人 padding=0、scale=1。6 mm 用来应对离散采样、基座微动和跟踪偏差，不能保证覆盖任意跟踪失误。托盘内部净空 220×160 mm，腔深 40 mm，顶部开放。测试把 218×158×38 mm 检查盒放在腔内逐一排除相交。

**算一次桌面。** 本机读取到 `T_W_P` 的平移约 (3.34×10⁻⁷, −2.64×10⁻⁹, −8.52×10⁻⁷) m，偏航约 1.50×10⁻⁸ rad。桌板在 P 的中心高度约 0.295000855 m。加半厚 0.025 m 得 0.320000855 m，即 320.000855 mm。`base_link` 本身比 P 高 95 mm，混用会造成远大于夹爪尺寸的误差。

**算一次托盘。** 0.25 rad 约为 14.324°。东壁中心在 M 为 (0.115, 0, 0.03)，在 P 约为 (0.761425, 0.348451, 0.350001)。外上角在 M 为 (0.12, 0.09, 0.05)，先按偏航旋转再加模型平移，在 W 约为 (0.7440, 0.4369, 0.37)。单测另设 P 在 W 的平移 (0.1, −0.15, 0.003) 与偏航 0.4，碰撞体局部偏航 0.2，模型偏航 0.6，最终朝向为 0.4 rad。对照独立三角计算，可发现漏乘局部位姿或正逆变换弄反。

`generate_world_sdf` 展开 include 后提供尺寸和局部形状，`scene/info` 在本机仅返回 visual。`pose/info` 独立对照运行时模型、Link 和机器人位置。单测再比较源 SDF 的 visual 与 collision、角点和弧度。两个 Transport 接口仍来自同一个仿真器，无法证明实物制造公差。实验没有使用视觉识别、实物标定或 OctoMap。

## 哪些条件会使旧计划失效

此处的场景版本只对应参与规划的几何、坐标关系和碰撞策略，预览另有自己的有效期。`scene sync` 先占用执行与规划共用的入口，检查 `EmbodiedBotSim`、停稳和源身份。在切换前用副本检查当前机器人与候选布局。删除或创建只针对已识别的 `test_obstacle`，在 SDF 观察到结果后再对 MoveIt 按 ID 执行 ADD 替换或 REMOVE。两层 `is_diff` 保留机器人状态。外来物体不删，异常附着、OctoMap、变动的 SRDF 许可或 padding 均会拒绝同步。

- 对比 `object.pose @ primitive_pose` 的结果，形状次序、四元数正负、颜色和常规关节反馈不产生新版本。尺寸容差 10⁻⁷ m，物理对账使用 10⁻⁴ 的齐次矩阵元素容差，已写入的 MoveIt 快照监测使用 10⁻⁶。`scene show` 给出每个物体首个形状的平移与角差作为诊断，`diff` 比较全部子形状。
- 以源时间和接收时间共同约束 Gazebo 位姿，接收年龄最多 250 ms，允许比已处理的时钟领先 50 ms。同步时核对 SDF 与位姿，持续比较基座与场景锚点，允许 1 mm、0.002 rad（约 0.115°）。这比半个试验块裕量小。保留 0.5 s 停车窗口、里程计相对出生点 5 mm 限制、120 ms 内同戳 TF 与 FK 对账。位姿来自仿真只读接口。
- 无许可可预览，发令还要复查唯一槽、起点、开口、基座、服务来源、控制器、工具、版本、会话、有效期和下发轨迹逐字段一致。临发令前再读权威场景。预设、直接开合及同步写入不能与受管执行并行。取消仅针对已发目标 UUID，等待下游终态与实测静止窗口，停止未确认时保留锁。
- 运行中约每 0.12 s 取一次完整场景，超 0.5 s 无回包即撤销，规划或同步总预算 12 s。场景变化会中断当前动作。此处没有跨进程原子提交，检查和发送间或两次轮询间极短的外部改写仍可能漏检。静态几何尺寸在同步时读取，运动期间不连续重读物理 SDF。必须独占域，禁止额外控制客户端或动态改变实验布局。
- 失败后先看 `scene show` 和 A 的日志。确认停稳、场景来源和控制器身份，再用 `scene sync` 读真实布局，或用 `scene clear` 恢复。`move_group` 退出后实验室入口延迟 2 s 重启该进程，发布端身份变更使旧会话失效。受控世界 `reset.all` 沿用已有整组退出策略，待进程完全结束后重新启动 A、B。都要重新同步、预览和显式使能，不恢复旧运动。

## 路径怎样接受检查

起点为六轴全零，目标为 (1.2, 0, 0, 0, 0, 0) rad。`arm` 从 `arm_base_link` 到 `tool0`，实际 TCP 为 `grasp_frame`，沿法兰 X 偏移 77.5 mm。初始开口约 0 mm，TCP 在臂座系为 (0.3875, 0, 0.35) m。`/check_state_validity` 空组先查整机起点和目标，再由 OMPL 的 arm[RRTConnect] 搜索。单请求允许 2 秒、2 次尝试，实验室 `longest_valid_segment_fraction=0.0001`（相对关节空间最大范围的无量纲比例）。未设置可复现随机种子。只有预览阶段可在同快照下因加密碰撞失败重新取候选，最多共三个，`rejected_candidates` 保存失败样本。

JTC 100 Hz，物理步长 1 ms。Task 10 只合并同向共线点，停靠拐点用五次多项式定时，保留 45% 速度、50% 加速度和关节限位。发送的相邻带导数点间隔最多约 50 ms。起始 250 ms 由实测位置速度到首点按三次 Hermite 估计，后续由位置、速度和加速度重建五次样条，末端再保持 250 ms。真实接单时刻有调度误差，以起点 0.005 rad、速度 0.02 rad/s 限制并另存实测回放。

FCL 使用同一 URDF、SRDF、场景和 ACM，碰撞查询不限制规划组。预览最大时间步长 10 ms，再加密到 5 ms，发令前 5 ms 复算。相邻关节角差超 0.01 rad 会拒绝。基准轨迹只有第一轴明显转动，指尖最远约 0.425 m，实测 10 ms 样本最大角差 0.00672 rad，对应弧长约 2.86 mm。对比试验块最薄 55 mm，托盘壁 10 mm。多轴运动的位移会叠加，边角掠过尤其可能漏检。`gap_m` 是 FCL 对机器人与场景物体的最小**采样**间距，含规划裕量，排除自碰撞距离和地面。自碰撞另查。遇碰撞时仅记录首个碰撞前的正距及碰撞样本，不能据此推断连续安全。

## 六个实验的读数

以下记录取自调参前一次完整的本机回归，OMPL 比例为 0.0002。保留这轮数据是为了展示一条实际被淘汰的候选。最终配置的复测见文末。`comparison` 测试把物理步长保持 1 ms，将实时因子设为 0.65，给 100 Hz 关节记录与高频接触回调留出时间。下表给出 plan_id 前七位方便检索，不能拿它们重新执行。原始记录以 `scene-e1752539` 开头。

### E1　只从副本拿走桌板

查询 q=(0, 0.30, 0.15, 0, 0, 0) rad。副本最初报告 `left_finger_link / workbench` 和 `right_finger_link / workbench`。只从副本删除 0.54×1.10×0.05 的子形状后，同一状态有效，最近为方块和左指，85.303 mm。从正式服务再读，工作台仍有五个形状，恢复副本后同样两对碰撞重新出现。未执行此状态。RViz 的 Lab scene 和坐标轴只用于观察。

下图为本机 RViz 的 detour 布局。蓝色模型标出当前姿态，半透明模型显示预览，轴线标出目标。看图可定位大幅错位，碰撞结论要查服务读回和整段轨迹。

![RViz 中的工作台、托盘、试验块与绕行预览](planning_scene.png)

### E2～E4　保持起终点

每次从实测关节重新请求，下表的起点误差为相对零位的最大绝对关节误差。规划时间为最终候选的 OMPL 秒，轨迹时间为仿真秒，净距为 10 ms 预览采样。前两组各执行第三轮，返回各自单独规划、复验和下发。

|实验与轮次|编号前缀|起点误差 rad|规划 s|轨迹 s|最小采样净距 mm|结果|
|---|---|---:|---:|---:|---:|---|
|E2.1 clear|3edc3bf|<1e−9|0.0419|3.5833|143.439|仅预览|
|E2.2 clear|ccf2779|<1e−9|0.0478|3.5833|143.439|仅预览|
|E2.3 clear|fc41ddc|<1e−9|0.0306|3.5833|143.438|实际到位|
|E3.1 detour|3e5be50|0.0000094|0.1010|4.7953|0.762|仅预览|
|E3.2 detour|5aef431|0.0000094|0.1174|5.2212|0.478|仅预览|
|E3.3 detour|0827006|0.0000094|0.0900|4.7602|0.213|先拒绝一条候选，另取合格路径到位|
|E4.1～3 blocked|无|<0.00001|未进入搜索|无|目标相交|3 次拒绝、0 下发|

P0 靠第一轴转动。加入 detour 后首尾仍合法，旧轨迹以 5 ms 复算在第 305 个样本（从 0 开始），t=1.51865 s、q≈(0.34138, 0, 0, 0, 0, 0) 命中 `gripper_link / test_obstacle`。用物理尺寸复算仍撞，首次为第 312 号、t=1.55347 s、q₁≈0.36250。实际执行过的编号本就失效，测试另取未用编号 `67edc7d`，重复同步后仍可 inspect，变更后两个编号都被拒绝。

P1 的第二轴绝对角最大约 0.12649 rad，第三轴约 0.06209 rad，多个关节共同绕开障碍。E3.3 被淘汰的候选在 4.73982 s、q≈(0.85032, −0.06264, −0.12633, −0.03035, 0.01010, 0.16223) 掌体碰撞。该记录位于 `rejected_candidates`，没有控制器目标。

|实测|P0|P1|
|---|---:|---:|
|执行请求至完成墙钟 s|6.253|8.538|
|发令前复算点数|771|1011|
|5 ms 采样净距 mm|143.437，方块和左指|0.133，试验块和左指|
|反馈帧数|407|555|
|反馈回放净距 mm|143.438|0.156|
|FK 对目标 mm / °|0.00363 / 0.00102|0.00588 / 0.00110|
|Gazebo 指垫与腕部对目标 mm / °|0.00407 / 0.00107|0.00731 / 0.00119|
|相对落稳基座最大平移 mm|0（记录精度内）|0（记录精度内）|

同一轮中两条返回轨迹编号 `ade2d2a` 与 `b461b8e` 也均确认停稳。四条轨迹的 12 关节实测回放未检出碰撞。Gazebo 地面和试验块接触订阅只记录到轮胎支撑，P0 和 P1 分别有 16256、22192 条接触条目，包含四对轮地关系。没有给每个桌腿、托盘和方块安装独立接触传感器，不能把这一结果扩大为全世界物理接触证明。

E4 将同名块移到终点。起点、旧障碍中点 q₁=0.6 均合法，q=(1.2, 0, 0, 0, 0, 0) 同时命中掌体、左指、右指与试验块。三个请求均为 `GOAL_COLLISION`。跟踪控制器 Action UUID 集合无增量，整场 JTC 日志恰好四次收件，属于 P0、P1 和两条返回。封堵拒绝单独统计。

### E5　夹爪能过，为什么方块撞了

副本只保留机器人和隔离横梁，再加入原 SDF 的 60 mm 方块。实际夹持 Link L 为 `gripper_link`。同一 60 mm 开口下，两根 12 mm 宽手指的外宽已达 84 mm。沿横向，原方块没有突出。因此选竖直法向，在第一轴 0.6 rad 附近放一条 80×40×10 mm 横梁，中心 z=470 mm，顶部 475 mm。

零位手掌中心 z=505 mm，厚 45 mm，最低点 482.5 mm。手指厚 26 mm。方块中心相对 TCP 偏移 (+7, 0, −9) mm，绕局部 Y 转 0.20 rad，最低点约 496−30(cos 0.2+sin 0.2)=460.64 mm。两次检查共用第一轴 0～1.2 rad、每步 0.005 rad 的 241 个样本，其余五轴为零。空爪最小采样间距 7.5 mm。携物在样本 93、路径比例 38.75%、q₁=0.465 rad 首次报告 `beam / cube`。这里的 0.3875 是归一化比例，未模拟执行耗时。只证明这条轨迹发生碰撞。

[Payload](../ros2_ws/src/embodied_tools/embodied_tools/payload.py) 把事件和试验触发分开。`recover` 先要求观测与唯一世界方块相符。`allow` 只临时修改方块与两根手指的 ACM 项，`cancel` 恢复原值。`attach` 计算 `T_L_O = inverse(T_P_L) @ T_P_O`，恢复 ACM 并用 AttachedCollisionObject 的 `touch_links` 允许左右两根完整手指接触，无法细到指垫。Jazzy 在附着 ADD 时会移除同 ID 世界物体，再显式重复删除会导致导入失败。每步检查 ID 归属、形状、位姿和权限。

手臂转至目标后，`release` 用新 `T_P_L @ T_L_O` 还原方块，世界位置由 (0.3345, 0, 0.496) 变为 (0.082950, 0.367689, 0.496) m。测试检查重复事件、无位姿跳变、其他许可保留与临时许可撤销。模拟应用成功但应答丢失，状态进入 unknown，禁止再转换，保留附着现场。重建对象不会假定已释放。须先独立确认世界位姿、唯一归属和许可，显式 `recover` 才能继续。此处没有向 Gazebo 绑定或移动方块，也没有验证物理抓取。

### E6　失败以后怎么恢复

先预览再移动同编号障碍，未用计划被拒绝。clear → detour → blocked → wide → clear → detour → clear 对应版本 1～7，无块时四个对象，有块时五个。同步同一布局不变号。修改前后用状态查询验证旧位置释放、新位置阻挡。以下故障在独立 Gazebo 运行期间注入，只有 MoveIt 接收了测试用的方块改写。

|注入|实测结果与恢复|
|---|---|
|规划 CHECKING 阶段外部改写 cube|`SCENE_CHANGED ['cube']`，无编号，无发令，重新同步恢复|
|停稳时暂停本测试的 move_group|12.003 s 返回 `SCENE_TIMEOUT`，恢复进程后先重新读，再同步，旧编号拒绝|
|正常关闭本测试的 move_group|监测到服务消失，撤销许可。重启后权威世界为空，重新同步才可预览|
|运动中在 MoveIt 改写 cube 的 y 20 mm|拒绝并发切换实体，按目标取消。JTC 终态 5，约 0.449 s 后确认停稳，许可关闭。show 定位到 cube，sync 修复|
|静止 reset.all|受控整组退出。重启零位静止，未自动发令。旧编号拒绝，恢复 detour 可重新规划，clear 清理|

## 排障

下表的 `scene`、`inspect` 在 B 的 `arm_plan>` 提示符下输入。其他命令在仓库根目录、相同的 ROS 域和 Gazebo 分区执行。出现异常先撤销许可，确认停稳后再改动布局。身份不明、未知附着、停止未确认时保留现场，禁止重发。

|症状|第一条检查命令|关键输出|修复与复验|
|---|---|---|---|
|RViz 能看到物体，规划却穿透|`scene show`|查 `objects` 是否为空、`diff` 是否列出工作台，核查 `reason`|停稳后 `scene sync`，再 show 确认四个固定 ID 和空差异。跑 E1 确认手指撞桌|
|试验块错位|`gz topic -e -n 1 -t /world/manipulation_lab/pose/info`|查 test_obstacle、机器人和 base_footprint，detour 的世界偏航为 0.6 rad|按同帧位姿重新合成，核对 m 和 rad。同步后检查 `first_pose_error_m_rad`、`diff` 并复测 P0|
|托盘腔被填满|`scene show`|tray 应有一底四壁，底厚 0.01 m|核对运行时 SDF，保留五个独立形状，修正后重启同步。跑 `test_lab_geometry` 检查内腔|
|物体重复或旧几何残留|`scene show`|查四个常驻 ID 和至多一个 test_obstacle，关注未知实体或重复 ID 报错|移除额外写入源，身份明确后 `scene clear`，再连续两次 `scene detour`，核对只有五个 ID、版本不重复增加|
|布局改变后旧编号似乎仍可执行|`inspect`|核对 session、revision、plan_id。重复同步相同布局允许保留编号|保持禁用，核查是否连到另一实例。只在隔离回归跑 comparison，验证真正变更后的 `REJECTED` 和控制器计数|
|释放后方块跳回原位|`/usr/bin/python3 -m pytest -q -s ros2_ws/src/embodied_bringup/test/test_scene_geometry.py -k payload`|检查 E5 的释放位置，x≈0.083、y≈0.368 m，附着数 0|保留附着瞬间相对变换，使用释放时的工具位姿。核对世界唯一归属、临时许可和往返误差。Gazebo 中的原方块本实验始终未搬动|
|控制器不动|`ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'`|查快照、许可、忙闲与故障，查 A 中拒绝原因|静止且身份正确时核对四个 active 控制器、`scene show` 和有效预览。仅在确认路径后使能并执行新编号，检查终态 4 和 `stop_confirmed`|
|重启后场景丢失|`scene show`|服务暂不可用或 `objects` 为空、session 变化|等待服务唯一且监控正常，`scene sync` 后重新 show、预览。reset 后先重新启动 A、B，旧编号应拒绝|

## 最终配置复测

同一 detour 布局下，0.0002 曾出现一次连续三条候选都在加密检查时碰撞的请求，未下发。试用 0.00005 时，OMPL 一次搜索约 0.61 s，场景查询触发 0.5 s 超时，许可撤销。最终只调整实验室的 OMPL 比例为 0.0001，保留超时和独立样条复查。遇到 `SCENE_TIMEOUT` 时先查服务和负载，确认静止后重新同步。遇到 `PATH_COLLISION` 时核对碰撞对象和时间，不能放宽校验来执行失败样本。

本机 `arm_plan session` 连续 12 次独立预览全部通过，每次首条候选通过，墙钟 0.385～0.600 s。只执行最后一条 `6b1da75`，发令前 5 ms 采样的最小净距为 0.0287 mm（相对每面已外扩 6 mm 的试验块）。控制器返回 4，TCP 位置误差 0.00400 mm，确认停稳，随后 disable 和 clear，版本从 2 变为 3。结果见 `data/runs/task11/session-6b1da75.json`。有限次成功不能保证随机规划每次都找到可用路径。

同一参数下，无界面复测的 `scene-89f0f5979ada4067a5b64ab280682626.jsonl.gz` 记录三轮对照。起点误差沿用上文定义。P0 三轮均小于 10⁻⁹ rad，P1 三轮为 9.78×10⁻⁶ rad。前两轮只预览，第三轮均重新检查并实际执行。到位误差由 Gazebo 指垫与腕部独立计算。

|布局|三次 OMPL 耗时 s|三次轨迹时长 s|第三轮 5 ms 复算|实际位置 / 姿态误差|
|---|---|---|---|---|
|clear|0.0634、0.0593、0.0694|3.5833、3.5833、3.5833|771 点，143.438 mm|0.00672 mm / 0.00105°|
|detour|0.1608、0.1456、0.2067|5.7990、5.8024、6.8033|1461 点，0.0334 mm|0.00430 mm / 0.00052°|
|blocked|三次目标碰撞，未搜索|无|无控制器新增目标|无|

旧 P0 在第 305 个样本撞到试验块，按原物理尺寸复查在 1.55347 s 仍会撞。两条返回路径也通过。四次执行均检查了控制器目标 UUID、预览与下发一致性、物理接触记录和关节实测回放。

最终配置的本地索引为 `data/runs/task11/results-89f0f59.json`，记录三份压缩文件名、控制器收件日志、E5 输出和测试摘要。故障轮 `scene-031ab36` 在 12.021 s 返回同步超时，运动中发现方块变位后约 0.472 s 确认停止。重启轮 `scene-6680536` 没有 JTC 收件。两组专项合计 6 个 pytest 用例全部通过。日志仍有系统 Python 依赖弃用提示，测试进程重新初始化时还出现 rcutils 错误状态被覆盖的诊断。检查实际服务回包、Action 终态及 JTC 收件均符合断言，未屏蔽诊断。

### 回归范围

开发前在 Task 10 基线上复跑了 8 包，125 条测试记录及 4 项跨语言心跳通过。历史文档提到过实验室 reset 应答超时，这次基线未复现。加入场景功能后，`scripts/test.sh` 全量运行得到 133 条记录，零错误、零失败、零跳过，另有 4 项心跳通过。以上计数含 CTest 和 pytest 两层。随后修改实验室 OMPL 分辨率，重新执行环境检查、构建和场景专项测试。空场的原始参数未改动。未运行远端 CI 或真机。

下表中的“副本”指没有控制器出口的本地 MoveIt，“仿真”指在独立域运行 Gazebo 和控制器。`check_pose` 的超限输入为离线变换测试，实际运动时同步记录基座位姿，未主动驱动底盘制造漂移。

|编号|结论|验证位置和观察|
|---|---|---|
|A01|PASS|Task 10 基线、版本和唯一 JTC 出口见首节与回归范围|
|A02|PASS|仿真静止启动，未同步拒绝预览，运行时 SDF 与四个常驻对象逐项对应|
|A03|PASS|`test_lab_geometry`、`test_composition` 验证表面、旋转、空腔及单位|
|A04|PASS|E1 的正式读回与副本复查一致，E3 再检查变更后的场景|
|A05|PASS|仿真布局版本 1～7，wide 后原封堵点放开，重复同步保持编号|
|A06|PASS|E1 仅移除副本桌板，恢复后重现两对碰撞|
|A07|PASS|E2 实际到位并另行规划返回，指垫误差见上表|
|A08|PASS|E3 旧编号拒绝，P1 实际到位并返回|
|A09|PASS|E4 三对碰撞、三次拒绝，Action 无新增目标，JTC 收件总数 4|
|A10|PASS|E3 首尾有效，段内第 305 个样本碰撞，另查未膨胀尺寸|
|A11|PASS|E5 副本检查附着前后唯一归属、释放变换和许可恢复|
|A12|PASS|E5 仅副本，空爪通过，携物在样本 93 碰横梁|
|A13|PASS|E3 和 E6 在仿真拒绝失效版本与旧会话。离线拒绝 2 mm 平移及 0.003 rad 旋转|
|A14|PASS|E6 仿真按目标取消、同步失败撤销许可。副本丢应答锁定，保留附着物|
|A15|PASS|E6 重启和 reset 后重新同步，旧编号拒绝，重置后新实例 JTC 收件 0|
|A16|PASS|`arm_lab`、`moveit`、`planned_path` 验证 TCP、开口、预览、互斥、取消与撤销许可|
|A17|PASS|实际 CLI 会话、RViz 截图、无 GUI 回归、故障恢复与本地结果文件|
