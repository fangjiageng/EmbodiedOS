# EmbodiedOS V0.1 · Task 05｜用 ros2_control 驱动四轮移动操作机器人

请在当前 EmbodiedOS 仓库里直接完成 Task 05。先读规范和代码，再自主实施、构建、启动、排错、复测、更新文档。不要只给实施方案，也无需每个子任务结束就等我确认。在当前权限内解决普通代码和环境问题。保留我已有的改动，不擅自重置、清理、提交、打标签或推送 Git，不修改宿主驱动、全局 Shell 或系统软件源。

我有 Agent 和 Python 开发经验，刚开始学习机器人运动学。请保持仓库简洁，关键代码写中文注释，重点解释一条命令怎样变成真实的仿真动作，以及怎样从反馈判断成功。给出能亲手重复的小实验。只操作隔离的 Gazebo 仿真，禁止连接、启动或给真实硬件发命令。

## 一、完成标准

目标环境为 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、gz_ros2_control、ros2_controllers。沿用 Task 02 修订后的四轮独立驱动、左右差速滑移底盘、六自由度机械臂和双指平行夹爪，复用 Task 03 的机器人内部 TF 和 Task 04 的三个世界、/clock、生成与清理机制。实际关节名、尺寸和启动参数以仓库为准。

交付时我应能在一个终端启动受控仿真。机器人启动后保持静止，只有收到显式命令才运动。另一个终端能用键盘遥控，也能按需运行四个可重复的演示。

| 演示 | 肉眼能看到什么 | 必须读取的证据 |
|---|---|---|
| base | 前进、停止、后退、左右转、停止 | 四轮反馈、轮式里程计与 Gazebo 世界位姿 |
| arm | 机械臂平滑到达两个合法关节姿态并保持 | Action 结果、目标与实测关节角、末端 TF |
| gripper | 两指对称打开、闭合、重新打开 | 主关节及从动手指实际位置、内侧净开口 |
| combined | 机械臂收纳、底盘短距离移动、确认停车、机械臂到准备姿态、夹爪开合、机械臂收回 | 每步完成条件、失败原因、最终停止状态 |

仅做仿真控制、最小演示客户端、诊断和验收。Task 06 再做通用状态监控节点，Task 07 再做自定义服务与应用级 Action，Task 08 再采集传感器数据。本次不做 Nav2、MoveIt 2、逆运动学、自动抓取、物体识别、传感器融合、Agent 或真机驱动。

## 二、T05.1 · 读仓库并测量改造前基线

1. 阅读适用的 AGENTS.md、README、docs 下的架构、路线、建模、坐标和仿真文档。检查 Git 状态、ros2_ws/src、scripts、CI。先跑既有构建和回归，区分原有失败和新增失败。之前的规划不能当作执行记录。
2. 检查实际发行版、Gazebo Sim、gz_ros2_control、ros2_control、ros2_controllers、控制 CLI、control_msgs、键盘工具及依赖版本。通过 ros2 pkg、ros2 control、接口定义、插件描述和本机 --help 核对 API。依赖放进对应 package.xml，按现有脚本解析。缺少管理员权限时记录最小安装命令并继续独立工作。
3. 展开实际 Xacro，核对四个独立 continuous 轮关节的名称、方向、半径、左右中心距、前后轴距，机械臂实际活动关节顺序、单位、位置/速度限制，夹爪主动与 mimic 关系、零位净开口和行程。核对 SDF 转换后关节是否保留，尤其检查 mimic 和固定关节合并。不要照抄以前建议的 0.075 m、0.42 m 或 0.08 m。
4. 启动 Task 04 的 empty_world 无图形基线。记录生成实体、/clock、原始关节桥、/joint_states、/tf、/tf_static 的负责节点，检查是否存在遗留临时 odom、Gazebo DiffDrive 或重复插件。确认能取到独立于轮式里程计的 Gazebo 世界位姿。缺失前置功能时，修复本次必需的最小问题，不能用两轮样例、Mock Hardware 或假反馈代替 EmbodiedBot 的最终验收。

## 三、T05.2 · 模块边界与双模式启动

原则上只新增 embodied_control 一个软件包，复用现有包和启动入口。以下是建议结构，可按仓库规范调整。

| 文件或模块 | 职责 |
|---|---|
| embodied_control/config/controllers.yaml | 控制器类型、接口、关节、更新率、容差和限幅 |
| embodied_control/urdf/ros2_control.xacro | 硬件接口及 Gazebo 配置宏，或由描述包持有通用接口宏 |
| embodied_control/launch/ 与 test/ | 必要的 spawner 编排与控制集成测试 |
| embodied_simulation/launch/simulation.launch.py | 保留原入口，选择被动或受控仿真，复用世界、时钟与生成逻辑 |
| embodied_tools | 小型演示客户端，按已有风格复用，避免四份重复节点 |
| docs/control.md | 控制架构、运行命令、调试、实验和源码导读 |

选定单向依赖。推荐 simulation 组装 description 与 control，向通用模型入口传递明确的配置路径或用一个轻量装配文件包含既有宏。不得让 description、control、simulation 互相循环依赖。不要复制整台机器人的 URDF、三个世界、仿真启动逻辑或另建完整控制框架。资源从安装空间解析，临时展开产物不入库。

保留既有启动默认行为。优先实现以下等价用户接口，已有参数名不同时提供实际命令。

```bash
# 两种模式分开运行
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=false
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=true gui:=false
```

| 数据或组件 | Task 04 被动模式 | Task 05 受控模式 |
|---|---|---|
| Gazebo 实体、物理引擎、/clock | 保留 | 复用，一个时钟来源 |
| ROS /joint_states | 原 Gazebo 只读桥，保留原有开关 | 只由 joint_state_broadcaster 发布 |
| 机器人内部 TF | robot_state_publisher | 同一份机器人描述、同一个发布职责 |
| odom → base_footprint | 无测试假里程计 | 由底盘控制器唯一发布 |
| 底盘、机械臂和夹爪命令 | 禁用 | gz_ros2_control 和对应控制器 |

受控模式自动关闭 Task 04 的 bridge_joint_states。显式配置冲突时提前给出清晰错误或明确覆盖并警告，不能默认启动两套反馈。不启动 ROS joint_state_publisher、GUI 展示发布器、Task 03 的静态 odom、Gazebo DiffDrive、第二个 controller_manager 或世界位姿到 odom 的旁路。允许保留测试需要的原生 Gazebo 只读诊断，禁止回写控制。

## 四、T05.3 · 接入仿真硬件接口

用本机 Jazzy 支持的 gz_ros2_control/GazeboSimSystem 和 gz_ros2_control::GazeboSimROS2ControlPlugin。在受控模式下生成完整 <ros2_control> 接口声明和 Gazebo 系统插件，向插件传入安装空间内的控制器参数文件。核对实际动态库、插件名、机器人描述和命名空间。让 Gazebo 插件创建并管理 controller_manager，不另外运行 ros2_control_node。

| 关节组 | 命令接口 | 状态接口与要求 |
|---|---|---|
| 左前、左后、右前、右后 | 每轮 velocity | position、velocity，四轮独立，不使用 mimic |
| 机械臂全部独立关节 | position | position、velocity，按 URDF 顺序建立名称映射 |
| 夹爪主动滑动关节 | position | position，按实际支持增加 velocity |
| 从动 mimic 关节 | 不声明任何命令接口 | 可用时声明状态，核实是否为独立物理读数 |

名称必须与展开后的 URDF 对应。不要给固定关节、纯参考帧或不存在的关节分配接口。区分 URDF mimic、控制插件推导的状态、robot_state_publisher 展示位置及物理引擎中的真实位置。若从动指只在 TF 中移动，必须修复或明确标记物理联动未通过。

统一生成时关节初值、仿真实体实际姿态和控制器首次接管的目标。轮速初始为零。机械臂和夹爪不能在接管时突然跳到全零或越限。核查 Gazebo 插件对未认领关节的 hold_joints 行为。不能把该机制当作轨迹控制器成功保姿的证据。

## 五、T05.4 · Controller Manager、状态反馈与启动顺序

加载以下四个标准组件并核实真实插件类型。

| 实例名建议 | 类型或职责 |
|---|---|
| joint_state_broadcaster | joint_state_broadcaster/JointStateBroadcaster |
| base_controller | diff_drive_controller/DiffDriveController |
| arm_controller | joint_trajectory_controller/JointTrajectoryController |
| gripper_controller | 优先本机支持的平行夹爪 Action 控制器 |

从现有 Gazebo 物理步长推导合理 update_rate，例如步长 1 ms 可先试 100 Hz，记录实测更新及 /joint_states、/odom 频率。核查 controller_manager 和各控制器实际生效的参数，不能只确认 YAML 存在。所有依赖仿真时间的节点和演示客户端均启用 use_sim_time，消息填入同一时钟域的时间戳。

采用 spawner 或标准生命周期服务。以世界和机器人就绪、管理器服务存在、硬件可用、广播器激活、控制器激活、首条有效反馈及 Action 可用作为启动条件。按依赖编排，不能只依靠固定 sleep 或进程退出。检查 spawner 退出码与 active 状态。失败时输出具体缺失接口、阶段、插件或参数并清理本次进程。

暂停启动时避免“等待更新才能切换控制器，等待控制器激活才恢复物理”的相互等待。可显式采用受控单步初始化或提示恢复后再激活。在真实反馈和控制器就绪前禁止演示发送运动指令。使用单调墙钟限制启动和清理等待，仿真暂停不能无限阻塞。

提供一个可重复执行的检查入口，复用 CLI 或测试辅助函数即可。展示管理器数量、硬件状态、四个组件的生命周期、命令接口实际认领者、反馈时间和缺失项。

```bash
ros2 control list_controllers
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 topic info /joint_states --verbose
ros2 topic info /cmd_vel --verbose
ros2 action list -t
```

## 六、T05.5 · 四轮底盘、里程计和 TF

用实际关节名称把左前、左后组成左侧，右前、右后组成右侧。同侧共用速度目标，四轮仍有各自反馈。wheel_separation 是左右轮中心的横向距离，wheelbase 是前后轴距。先用真实几何半径和轮距，不用拟合参数遮掩关节轴或单位错误。

对外统一 /cmd_vel 为 geometry_msgs/msg/TwistStamped，/odom 为 nav_msgs/msg/Odometry。通过控制器生效的 remap 将 ~/cmd_vel 和 ~/odom 对接到上述接口，检查发布者和订阅者连接。使用 linear.x 和 angular.z，单位为 m/s 和 rad/s。设置 open_loop=false，依据硬件可用性选用轮位置或轮速反馈。启用 odom TF，odom_frame_id 为 odom，base_frame_id 为 base_footprint 或当前真实底盘根帧。不得重复发布已有 base_footprint → base_link。

在 docs/control.md 用俯视示意和通俗语言说明差速原理。令 v 是前进速度，w 是偏航角速度，W 是左右轮距，r 是半径。理想近似下左侧轮角速度为 (v−wW/2)/r，右侧为 (v+wW/2)/r。直走时两侧同向，原地左转时左侧后退、右侧前进。用真实尺寸和一条实测命令核对四轮符号及数量级，避免在应用层重复实现底盘控制器。

初次仿真可用 0.15 m/s、0.4 rad/s 的低速命令，先试 0.3 m/s、0.6 rad/s 的上限和 0.5 s 的非零命令超时，按本机 Jazzy 参数定义配置线速度、角速度和加减速限制。以实际有效参数和模型承受能力为准。不得通过禁用超时来使一次性速度命令长期生效。

从 Gazebo 独立读取位姿，与 /odom 对齐时间、初始位置、朝向和实体原点偏移，再比较相对位移和展开后的偏航角。测量前后直行、左右原地转向和至少一个弧线动作。记录滑移、侧向漂移、方向及误差，不把轮式里程计直接当作仿真真值。若车轮空转或无法原地转向，按轴向、接触、轮距、载荷、摩擦与物理后端逐项诊断。必要时用单独标定工况调整有效轮距，在独立方向或弧线工况复测，保留调整前后的原始结果。禁止靠移动模型坐标、改写里程计或关闭轮地碰撞来通过测试。

## 七、T05.6 · 六自由度机械臂关节轨迹控制

使用 JointTrajectoryController 和 /arm_controller/follow_joint_trajectory，类型 control_msgs/action/FollowJointTrajectory。基于当前模型选两个有明显区别且不碰撞底盘、地面和传感器的姿态，例如 stowed、ready。以关节名绑定位置，展示单位和实际取值。不要抄一组未经验证的六轴角度，不给两轮旧结构编写兼容分支。

1. 获取当前实测关节位置，从邻近状态平滑起步。轨迹提供完整独立关节集合，数组长度匹配、数值有限、时间严格递增，按速度限值和插值峰值留出余量。控制器配置路径和目标容差及合理到达时间。position 接口也要在客户端校验轨迹，不假设 URDF 声明自动约束整条轨迹。
2. 先做单关节小角度测试，再做 stowed → ready → stowed 多点轨迹。记录 Goal 是否接受、反馈、最终状态、结果错误码、各关节目标和实测误差以及 tool0 相对基座的变化。成功后观察至少 2 个仿真秒的保姿漂移。初始建议最大稳定误差 0.05 rad，依据模型和控制器实测说明实际容差。
3. 测试一次运动中取消。等待标准 Action 的取消确认和最终状态，再查看关节是否停止继续向旧终点运动。验证可以从当前实测位姿重新下发合法轨迹。若控制器未就绪、关节缺失或状态过期，演示不得继续。
4. 在客户端拒绝越界、非有限、重复关节和时间倒序的目标，并单独测试控制器对格式错误目标的反馈。区分“客户端拦截”和“控制器拒绝”。不要为了通过测试取消轨迹容差，也不能声称已完成任意轨迹的碰撞规划。

## 八、T05.7 · 夹爪开合和实际开口测量

优先使用当前 Jazzy 可用的 Parallel Gripper Action Controller 及 control_msgs/action/ParallelGripperCommand。检查本机控制器插件、实际 Action 名称、消息结构和接口要求。若发行包差异必须采用兼容的标准位置夹爪控制器，说明原因及其 GripperCommand 等实际接口。不要混用两种消息格式，不要求同时维护两种控制器。

- 从模型的关节轴向、mimic multiplier、offset、指尖内侧面和零位计算净开口与主动关节位置的对应关系。把总开口和单指行程分别标注。例如对称且零位闭合时，60 mm 净开口可能对应每指 30 mm 行程，必须以实际几何为准。
- 在无物体条件下至少完成三次打开、半开、闭合、重新打开。检查两侧手指的世界或局部位姿、对称性、实际净开口和终点误差。建议先以 3 mm 净开口误差排查。核实两个端点没有明显穿透或关节越限。
- 不能用主动关节值推算出的从动指位置作为独立物理证据。优先读取 Gazebo 实际手指 Link 位姿并投影到开合轴。只有 TF 或推导值时明确标注。将目标到达、堵转、超时、取消区分记录。空载开合通过不代表具备抓取力或已有物体抓取能力。

## 九、T05.8 · 键盘遥控、最小客户端与停止机制

只实现本阶段运行和验收需要的轻量客户端。优先评估已有键盘工具能否同时满足 TwistStamped、仿真时间、持续发令和松手停机。若不满足，编写一个简短 Python 终端遥控节点。无需引入新的 GUI 框架。按键建议 W/S 前后，A/D 左右转，空格立即请求停止，Q 或 Ctrl+C 退出。终端不能检测松键时，用按键续租或重复键事件配合短超时，说明实际操作。停止重复输入后不得无限重发上次非零指令。

- 发送端使用当前 ROS 仿真时间戳，正常行驶期间以明显高于超时要求的频率更新，例如 20 Hz。仿真时间停住或回退、状态丢失、退出和异常时清除本地运动意图，恢复后需要新输入。清理终端设置，尽力发送零速度。不要让自动演示和遥控同时给底盘发令。
- 验证两条独立停止路径。第一条为按空格或正常退出，客户端主动发零。第二条在隔离测试中让发送端突然停止发包且不发零，单独测控制器超时。记录最后有效命令、限速后目标归零、轮速和车体实际停下的时刻。区分超时触发与物理减速，不能以 /cmd_vel 不再有消息代替停车证据。
- 暂停期间仿真时钟不推进。专门测试运动中暂停、恢复以及 reset 后旧命令是否重新生效。处理演示客户端、控制器缓存和时间跳变。受控恢复前可采用显式清零、受控重新激活或干净重启。若无法阻止旧指令恢复，标明限制并将对应测试列为未通过。软件停止机制只用于当前仿真。
- 提供一个可重复运行的演示入口，例如 ros2 run embodied_tools control_demo --ros-args -p scenario:=combined。四个 scenario 共用现有客户端函数和反馈检查。每次仅运行显式选择的演示。底盘稳定停止后才能展开机械臂。任何一步失败，停止后续步骤，取消仍活动的目标、向底盘请求零速、验证结果并非零退出。不要写成一串 sleep，也不要提前实现 Task 07 的业务 Action。

## 十、T05.9 · 自动化验收与回归

沿用 scripts 和 CI。测试进程使用隔离的 ROS_DOMAIN_ID 与 GZ_PARTITION，确保客户端、Gazebo 和测试节点同域。测试前确认目标属于本次 Gazebo 实例。超时、清理使用单调墙钟，轨迹和命令时间使用仿真钟。等待真实订阅、有效状态和 Action 服务，记录采样窗口、单位和阈值。每项均需真实断言。只清理本次创建的进程和临时文件。

| 编号 | 必须验证的内容 |
|---|---|
| A01 | 原有工作空间、四轮描述、TF Demo 与 Task 04 被动仿真回归通过 |
| A02 | 三个世界均能分别启动受控仿真，只有一个机器人、一个管理器和一套有效反馈来源 |
| A03 | 四个组件 active，所有期望命令接口由正确控制器认领，无从动指命令与资源冲突 |
| A04 | 启动不意外移动，仿真时间有效，/joint_states、/odom、内部 TF 和 odom TF 均可查 |
| A05 | 前进、后退、左右转、弧线均有独立于轮速的世界位姿证据，记录里程计偏差 |
| A06 | 正常停车、意外断流、限速与超时有效，自动演示与键盘输入不冲突 |
| A07 | 键盘按键、停止、退出和终端恢复通过实际交互或伪终端测试，区分两种证据 |
| A08 | 机械臂单关节、多点轨迹、两组姿态、误差和保姿通过 |
| A09 | 机械臂取消、重新执行、异常目标处理通过，失败层级明确 |
| A10 | 夹爪至少三轮开合，净开口、对称性与物理从动关系有可验证证据 |
| A11 | combined 在空场连续完成三次，顺序正确、无意外运动、末态可重复 |
| A12 | 制造一次控制器不可用或 Action 失败，组合流程终止且无后续运动命令 |
| A13 | 暂停启动、运行中暂停恢复、reset、干净重启后无旧命令重放或重复实体 |
| A14 | 无图形测试可重复运行，测试退出码正确，关闭后无残留进程，原启动入口仍可用 |
| A15 | GUI 实际观察底盘、机械臂和夹爪，文档命令与实现一致，本地及远端 CI 分开说明 |

下面是建议的空场初始工况，执行前根据实际尺寸、出生区、限制与仿真性能明确测试时长和判据。不得在看到失败结果后单纯放宽阈值。

- 从停车开始以 ±0.15 m/s 分别持续发令 3 个仿真秒，停车后对齐起始航向，检查位移符号、有效距离和横向偏差。可先用有向位移大于 0.20 m 排除空转。
- 以 ±0.4 rad/s 分别持续发令 3 个仿真秒。独立实测偏航方向正确，初始建议有向角变化大于 0.35 rad，另报质心或底盘原点漂移。弧线应同时具备平移和旋转。所有轨迹必须检查姿态、碰撞及有限值。
- 对照 cmd_vel_timeout 和配置减速度确定停车时限。先以实测车体线速低于 0.02 m/s、偏航角速低于 0.05 rad/s 并持续 0.5 个仿真秒作为建议停车判据。没有独立速度读数时，用有时间戳的世界位姿差分，并说明滤波窗口。
- 完整动作集中在 empty_world。indoor_room 与 manipulation_lab 至少验证受控加载、静止和状态反馈，未经净空确认不要在工作台附近运行组合动作。CI 可保留短时无图形冒烟测试，完整回归在当前环境实际运行，明确两者覆盖差异。

遇到 WSLg 或渲染问题，优先完成纯服务端验证，单独记录 GUI 限制。遇到控制器不激活，依次核对仿真步进、管理器服务、参数文件安装、插件类型、接口名称、认领冲突和激活日志。若命令有数据但车不动，依次检查类型、重映射、时钟、命令超时、关节反馈和物理接触。不要通过移除关键断言、篡改世界位姿或伪造数据通过测试。

## 十一、T05.10 · 项目文档与最终交付

更新 README 快速启动、architecture、roadmap、simulation 中受影响的部分。把细节集中在 docs/control.md。使用简单图示，解释控制循环的 read → update → write，画出速度命令到四轮和关节反馈到 TF 的两条路径。用每侧车轮速度箭头说明直行和原地左转，用两指开合尺寸图解释单指行程和总开口。每个概念后用一句通俗中文总结，并给出一个能动手观察的实验。例如关闭速度发布端，看哪一层触发停车，或者只改变一个肩关节，观察 tool0 的变化。

最终回复只需一份交付总结，不额外创建大量报告。包括以下内容。

1. 实际环境、完成结论、关键改动文件及首次运行需要的最小依赖命令。
2. 从仓库根目录可复制执行的构建、被动或受控启动、控制器诊断、键盘遥控、四个演示、停止、重置、无图形回归命令。分清终端与启动顺序，演示和遥控互斥运行。
3. 实际关节到命令接口、状态接口、控制器和 Topic/Action 的映射表。指出哪些数据来自物理引擎、哪些是轮式估计或 mimic 推导。
4. 实测结果。底盘按工况列出指令、仿真时间、世界位移、里程计位移、航向变化、停车延迟及误差。机械臂列出到位与保姿误差，夹爪列出目标和实测开口，组合演示列出逐次结果。
5. A01～A15 逐项标记 PASS、FAIL、BLOCKED 或 NOT RUN，并附实测依据。混合项拆分子项。缺少依赖、没有实际运行、跳过、仅启动进程都不能记为通过。说明残留问题及 Task 06 可以复用的接口。
6. 按推荐顺序列出值得精读的 5～7 处源码，每处配一个“改哪个参数、观察什么、为什么”的小实验。给出建议提交信息 feat(control): drive four-wheel EmbodiedBot with ros2_control，不自动提交。

## 官方技术参考

执行时以本机安装版本、实际插件清单和消息定义为准。

- [Gazebo 与 gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)
- [Controller Manager 与 spawner](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html)
- [Joint State Broadcaster](https://control.ros.org/jazzy/doc/ros2_controllers/joint_state_broadcaster/doc/userdoc.html)
- [Diff Drive Controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)
- [Joint Trajectory Controller](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)
- [Parallel Gripper Action Controller](https://control.ros.org/jazzy/doc/ros2_controllers/parallel_gripper_controller/doc/userdoc.html)

现在开始检查实际仓库，连续完成 Task 05 的代码、调试、验证和交付。完成后停止，不开始 Task 06。

