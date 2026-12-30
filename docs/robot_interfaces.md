# Task 07 · 一次机械臂请求怎样完成

[Task 12 抓放模式](pick_and_place.md)另提供 `/robot/pick`，复用同一执行槽和许可。只在专用布局中开放，标准实验室仍使用原来的规划接口。

从一个具体问题开始。你给机器人发出 `ready`，它接单了，现在能告诉用户“手臂到位”吗？先观察 `MOVING`，再看控制器结果、关节位置和速度。只有最后一组证据也通过，上层才返回成功。

本文面向本机隔离的 Gazebo 空场。[受管实验室](planning_scene.md)另提供 `/robot/scene`（`embodied_interfaces/srv/ManageScene`），与规划和执行互斥。该模式禁用旧预设和直接夹爪动作。许可约束本应用拥有的预设、[夹爪目标](arm_kinematics.md)和可选的 [MoveIt 计划执行](moveit2.md)。禁用时仍可只读规划。许可机制本身无法拦截直连控制器的其他 ROS 客户端，也不提供硬件急停、访问控制或碰撞检测。

## 1. 从仓库根目录启动

已安装 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic 的环境配置见[开发指南](development.md)。在仓库根目录执行。若环境检查明确报告系统依赖缺失，按需使用 `scripts/setup_env.sh --install`。

```bash
scripts/setup_env.sh
scripts/build.sh
```

**每个终端 A 到 E** 都先进入仓库根目录，运行以下命令。确认当前域没有真机、其他仿真或操控端。97 被占用时所有终端一起改成另一个空闲非零域。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=97
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
ros2 pkg prefix embodied_interfaces
ros2 pkg prefix embodied_tools
```

**A · 仿真**。沿用[已验证的空场](control.md)。等 `ready, initial=True` 和四个控制器 active。

```bash
ros2 launch embodied_simulation simulation.launch.py world:=empty_world use_control:=true gui:=false
```

**B · 监控**。沿用[两个只读节点](monitoring.md)，等时钟、TF、关节、里程计和控制器就绪。

```bash
ros2 launch embodied_tools monitoring.launch.py mode:=controlled use_sim_time:=true
```

**C · 应用**。仅启动 `robot_api`。没有隐式动作，初始许可为 false。

```bash
ros2 launch embodied_tools robot_api.launch.py use_sim_time:=true
```

**D · 客户端**。在这里做下面四个实验。E 用于持续观察和独立禁用。结束时先撤销许可，观察动作终态和新鲜反馈，退出客户端与观察命令，再依次在 C、B、A 按 Ctrl+C。若状态是 `STOP_UNCONFIRMED`，先查底层目标与反馈，不能假设机器人已停。

对于被动模式，先退出上面所有进程。A 使用 `use_control:=false`，B 和 C 都改为 `mode:=passive`。A 若关闭关节桥，B 同步指定 `bridge_joint_states:=false`。被动模式可查询状态，不能启用。C 不启动第二套控制器或监控。

## 2. 先认识应用入口

| 应用入口 | 类型 | 在本例中的角色 |
| --- | --- | --- |
| `/robot/state` | [RobotState.msg](../ros2_ws/src/embodied_interfaces/msg/RobotState.msg) | Topic 持续发布当前可见的状态，包括异常和执行中状态 |
| `/robot/get_status` | [GetRobotStatus.srv](../ros2_ws/src/embodied_interfaces/srv/GetRobotStatus.srv) | Service 快速读取一次权威快照 |
| `/robot/set_enabled` | `std_srvs/srv/SetBool` | Service 修改许可，不等待长动作结束 |
| `/robot/move_to_preset` | [MoveToPreset.action](../ros2_ws/src/embodied_interfaces/action/MoveToPreset.action) | Action 接收预设名，反馈进度，接受定向取消并给出终态 |
| `/robot/set_gripper_width` | [SetGripperWidth.action](../ros2_ws/src/embodied_interfaces/action/SetGripperWidth.action) | 接受净开口 m，与预设共用执行槽，见[夹爪实验](arm_kinematics.md) |

把一次 Action 想成一次带任务编号的 Tool Calling。请求送达、工具接单、控制器完成、实际关节稳定是四个事件。客户端等待应答超时，控制器仍有可能已经接单。此时查原任务和反馈，避免重发造成第二次执行。只想知道最新状态时，用 Service 就够了。要持续绘制曲线，订阅 Topic 更合适。

```mermaid
sequenceDiagram
    participant D as D 客户端
    participant A as C robot_api
    participant C as arm_controller
    participant M as B 监控
    M->>A: C++ 类型化观测与 Python 健康汇总
    D->>A: SetBool true
    A-->>D: 已启用，尚未运动
    D->>A: 上游 Goal U，名称 ready
    A->>A: 检查许可并占用任务槽
    A-->>D: accepted 与 PREPARING
    A->>A: 重新检查当前任务和输入
    A->>C: 下游 Goal V，FollowJointTrajectory
    C-->>A: 接单，持续反馈
    A-->>D: MOVING 与实测最大误差
    D->>A: get_status
    A-->>D: 同编号的状态
    C-->>A: SUCCEEDED 和 error_code 0
    A-->>D: VERIFYING
    M->>A: 连续新的关节位置和速度
    A-->>D: progress 1.0，SUCCEEDED 和 OK
```

上图中的 U 和 V 是两个不同的 UUID。[RobotApi.reserve](../ros2_ws/src/embodied_tools/embodied_tools/robot_api.py) 在接单时预留唯一任务槽。[PresetTask](../ros2_ws/src/embodied_tools/embodied_tools/preset_task.py) 保存上游句柄、下游接单 Future、下游句柄、结果 Future 和取消 Future。下游反馈还要核对当前任务对象与 UUID。Python 在此既是上层服务器，也是下层客户端。

## 3. 四个动手实验

下列实测来自本机独立无图形空场的一轮集成测试，使用真实 gz_ros2_control，未替换控制器。默认实时因子为 1。日志中的 wall 使用单调时钟，sim 使用仿真时钟。手动运行的起点和发现时延会变化。

### 实验一 · 观察与查询

机器人静止，C 已启动。E 持续观察，D 在另一终端读一次。

```bash
# E
ros2 topic echo /robot/state
# D
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
ros2 topic info /robot/state --verbose --no-daemon --spin-time 3
```

实测编号 30 的打包时间为 7.169 s，关节采样 7.160 s，里程计采样 7.150 s。`health_level=0`、`enabled=false`、`reason=DISABLED`。静止时编码器与里程计仍在更新。测试在运动中继续请求状态，按 `snapshot_id` 匹配订阅记录，精确比较全部字段，允许相同位置的 NaN。两次独立调用跨过一个发布周期时编号自然不同。

### 实验二 · 许可、拒绝和成功

D 先在禁用时发一次 ready。确认接单被拒后，等待 `reason=DISABLED`，再启用并依次发目标。一次只运行一条。

```bash
ros2 action send_goal /robot/move_to_preset embodied_interfaces/action/MoveToPreset '{preset_name: ready}' --feedback
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools preset_client ready
ros2 run embodied_tools preset_client stowed
```

直接拒绝没有自定义 Result。C 打印拒绝原因，查询服务继续展示真实任务。测试同时检查下游状态话题，在禁用请求和未知名称请求后记录到 0 个新目标。重复启用也没有运动。

同一轮中三次 stowed → ready → stowed 全部完成。首个 ready 耗时约 3.400 单调秒和 3.400 仿真秒，收到 32 次反馈，首条约 24.1 ms。到位时独立测得的六轴最大角误差约 7.7×10⁻¹¹ rad，稳定窗口 0.280 仿真秒。Gazebo 的 arm_link_6 位置变化约 0.22535 m。相同 stowed 再次请求时，仍发送保持轨迹并完整验收，该轮连杆位移为 0。九次查询耗时约 0.65～0.97 ms，包含静止时一次和动作中八次。这些是本机观测值，不保证网络时延。

### 实验三 · 主动取消与独立禁用

沿用实验二末尾的已启用收纳状态。D 运行小型客户端，等待第一条 MOVING 后再过 0.9 单调秒，使用本次上游 Goal Handle 取消。观察 `status=5` 和 `stop_confirmed`。

```bash
ros2 run embodied_tools preset_client ready --cancel-after 0.9
```

确认停止、恢复到 DISABLED 后，D 再执行下面三条。提前在 E 准备好禁用命令，等最后一个 ready 显示 MOVING 时执行。

```bash
# D
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools preset_client ready
# E
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
```

E 的成功只表示许可已经撤销。D 的动作会以 `ABORTED / DISABLED` 结束，客户端返回非零退出码符合预期。两种中断都要求再次显式启用。下表来自自动测试的两个独立目标，触发时实测速度超过 0.25 rad/s 且连杆已移动超过 4.5 cm。

| 操作 | 上游应答，单调秒 | API 处理到下游取消应答，单调秒 | 请求至观察者收到下游取消终态，单调秒 / 仿真秒 | 请求至停稳确认，单调秒 / 仿真秒 |
| --- | --- | --- | --- | --- |
| 主动取消 | 0.0014 | 0.0441 | 0.0205 / 0.030 | 0.421 / 0.430 |
| 禁用 | 0.0011 | 0.0345 | 0.0355 / 0.040 | 0.386 / 0.390 |

取消服务和目标状态是两路事件。API 每 25 ms 检查一次 Future，独立观察者可能先收到终态。停止时间包含重新采样并确认稳定的窗口。不能把这些耗时相加，也不能只看上游应答。

### 实验四 · 断流与恢复

退出手动实例，保持终端环境，在仓库根目录运行有墙钟上限的自动场景。该场景会在自己的空场中依次执行上述动作和断流实验。

```bash
cd ros2_ws
PYTEST_ADDOPTS=-s colcon test --packages-select embodied_simulation \
  --return-code-on-test-failure --event-handlers console_direct+ --ctest-args -R '^robot_api$'
colcon test-result --verbose
```

[真实测试](../ros2_ws/src/embodied_simulation/test/test_robot_api_sim.py)在单独启动的 API 上将内部观测重映射到 `/test/observation`，转发 C++ 的真实消息。在运动中仅停止转发，保留原始关节、TF、控制器和 Gazebo 观察者。看到 STOPPING 后恢复转发，让服务端有新证据确认停止。

实测 `ABORTED / DATA_STALE`，从断流到下游取消终态 0.380 单调秒、0.379 仿真秒，到停稳确认 0.730 单调秒、0.730 仿真秒。恢复后没有新下游 UUID，重新启用并提交新 stowed 才返回收纳位。若一直不恢复观测，停止确认可能超时进入锁定。

## 4. 读懂一帧状态

### 从源数据到同编号快照

[状态缓存](../ros2_ws/src/embodied_core/src/state_checks.cpp)继续按 URDF 关节名验证每条 JointState，保存每个轴的有效状态。应用需要一个可解释的关节采样时刻，因此额外保留独立轴齐全、通过校验的单帧。缺失某轴、结构错误或只有部分更新时，应用层的 `joints_valid` 变成 false，原有逐轴监控仍能定位原因。读数无效时可以保留上一次测量。空数组、零时间或默认填充的数值没有测量意义。

[Monitor::observe](../ros2_ws/src/embodied_core/src/robot_state_monitor.cpp)按 25 Hz 单调定时器向 `/embodiedos/monitoring/observation` 发布 RobotState，队列深度 3，无订阅者时跳过拷贝。它只填打包时间、两个嵌套消息、有效性、截止时刻与时间一致性，内部编号固定为 0。C++ 与 Python 无共享地址空间。通过该中间话题，Python 无需重新解析关节诊断字符串。

[Inputs](../ros2_ws/src/embodied_tools/embodied_tools/api_inputs.py)读取这份观测及 `/diagnostics` 中同一组的 `embodiedos/system` 和 `embodiedos/controllers`。不把 controller_manager 的其他诊断当作项目心跳。`robot_api` 不订阅自己的公开状态。一个进程持有一份发布缓存，默认 10 Hz，标志变化时立即更新，服务读之前复查有效期。典型情况下状态查询返回已发布的对象，若恰好过期或到达发布周期，则先生成并发布新编号。

### 字段对照

| 字段 | 写入时机、单位与取值 | 读取规则 |
| --- | --- | --- |
| `header` | API 的 ROS 打包时间，仿真秒，frame_id 留空 | 多个坐标系共存，不能用打包时间替代源采样时间 |
| `snapshot_id` | API 每次生成快照递增，从 1 开始 | 同进程 reset 继续递增，进程重启重新计数。跨重启不要只按编号去重 |
| `joints` | 原始 `/joint_states`，受控时 frame_id 为 base_link。轮和臂位置 rad、速度 rad/s、力矩 N·m，滑动指 m、m/s、N | 按 name 匹配四轮、六轴、主动左指。右指若存在就是源消息中的反馈，不填 TF 推导值。速度、力矩可以为空或不可用，实测 effort 为 NaN |
| `odometry` | `/odom` 的 pose 在 odom 系，m 和四元数。twist 在 base_footprint 系，m/s 和 rad/s | 轮式估计受滑移影响，不能等同于 Gazebo 真值 |
| `joints_valid`、`odom_valid` | C++ 判定后 API 再检查时钟、传输和过期条件 | 任何一个为 false 都不能发令。位置有效不等于有速度证据 |
| `joints_valid_until`、`odom_valid_until` | C++ 源时间加对应最大年龄，ROS 绝对时间，默认各加 0.5 s | 0 表示没有可用采样。消费者仍须检查有效位和接收端是否超时 |
| `time_consistent` | 两路均有效且源时间偏差在当前 `max_skew_s` 内，默认 0.10 s | 未做插值或硬同步。在线调整沿用 Task 06 的参数服务 |
| `health_stamp`、`health_valid` | 项目诊断打包时间及其可用性。API 分别检查诊断源年龄和本机单调接收间隔 | 缺失或过期时健康不可用，最近诊断仍可能显示历史时间 |
| `health_level` | DiagnosticStatus 的 0 OK、1 WARN、2 ERROR、3 STALE | 无有效诊断时默认 3。有效表示取得了结论，结论仍可能是故障 |
| `controllers_ready` | 新鲜的项目控制器结论为 ok | 被动模式 not_applicable、过期或 inactive 都是 false。实际发令另检查轨迹服务器 |
| `base_stopped` | 轮速、里程计和采样连续性共同判断 | 只表示观测窗口满足底盘停车判据 |
| `enabled` | 本应用当前许可，启动、禁用、异常及 reset 时为 false | 许可不触发轨迹，也不代表底层接口被锁住 |
| `ready_for_preset` | 许可有效、输入及环境就绪、起点合格且空闲 | 执行中为 false。真正接单与发令仍要复查 |
| `execution_state`、`active_preset` | 当前阶段及任务名称，夹爪任务名为 gripper，空闲为 IDLE 和空串 | STOPPING 正在清理，STOP_UNCONFIRMED 保留槽位 |
| `reason` | 当前阻塞项、阶段或首个停止原因 | 直接拒绝原因在 API 日志中，已结束的结果由动作客户端保存 |

公开与内部状态均用 reliable、volatile、KEEP_LAST，公开深度 5。新订阅者等待新样本，不把历史 READY 当作当前许可。诊断订阅同样深度 5。时钟订阅 best effort、volatile、深度 1，优先观察最近一步。服务和 Action 沿用 Jazzy 默认通信配置。外部工具应为接收设置独立墙钟超时。若 API 进程离线，旧快照无法自行改变。

### Service 与 Action 的字段

- `GetRobotStatus` 请求为空。`has_snapshot` 表示这个时钟周期内已经见到内部观测。未收到时返回 false、`message=WAITING_OBSERVATION`。`state` 始终携带当前打包结果。有缓存但过期时，仍可能是 true，要检查各有效位。正常情况下 message 复述 state.reason。
- `SetBool.data` 为 true 申请启用，false 撤销。`success` 表示许可操作是否生效，`message` 给出阻塞原因或正在确认停止。重复设置幂等。即使输入缺失，撤销也可执行。
- `MoveToPreset.Goal.preset_name` 支持 `stowed`、`ready`、`observe` 和 `pre_grasp`，其中 `ready` 仅限空场。不接受数组、路径和表达式。直接 REJECT 时客户端没有自定义结果。
- `Feedback.current_stage` 表示过程。`progress` 为已过仿真时间与计划时长之比，限制在 0～0.99，中断时冻结，最终验证通过才为 1。`max_joint_error_rad` 来自六个实测角度与目标之差的绝对值最大项。无有效读数时为 NaN 且 `error_valid=false`。
- `Result.success` 只在 SUCCEEDED 为 true。`code` 为程序判断用的结果码。`message` 包含首个原因、结束时最大关节误差、稳定仿真秒和控制器反馈次数。`stop_confirmed` 仅描述本任务的机械臂停止证据。中止和取消也可能已经停稳。

## 5. 从许可到停止

### 预设与起点

[预设选择器](../ros2_ws/src/embodied_tools/embodied_tools/preset.py)直接使用 [Task 05 的姿态和轨迹工具](../ros2_ws/src/embodied_control/embodied_control/demo.py)。按 `arm_joint_1` 至 `arm_joint_6` 的顺序，从名称映射取实测起点。已核对 [URDF](../ros2_ws/src/embodied_description/urdf/arm.xacro) 的对称限位和速度约束，以及[控制器的排列和到位容差](../ros2_ws/src/embodied_control/config/controllers.yaml)。轨迹构造器检查有限性、位置限制、时间递增及五次插值峰值速度。

本节使用零位到 stowed、stowed 到 ready 两段路径及逐轴容差内的起点。另有[经 observe 到 pre_grasp 的分支](arm_kinematics.md)。零位附近去 ready 会经过 stowed。中途取消后仍需重新检查位形是否落在允许范围。只在已验证的净空环境使用，未做路径搜索或碰撞规划。超出范围时应先排查或重新初始化独立仿真。

控制器成功还需 `FollowJointTrajectory.Result.error_code=0`。每轴误差上限取自配置，当前 0.03 rad。下游终态之后重新收集关节速度，六轴均不超过 0.05 rad/s，连续达到 0.25 仿真秒才确认稳定。成功还要求期间每个轴都在目标容差内。没有关节速度时保守地不确认停止。取消后不要求到达原目标。

底盘沿用 [Task 05 共享阈值](../ros2_ws/src/embodied_control/embodied_control/client.py)，用四轮绝对角速度不超过 0.1 rad/s、里程计平面速度小于 0.02 m/s、偏航角速度小于 0.05 rad/s 持续 0.5 仿真秒。相邻样本间隔超过 0.16 仿真秒就重计。原演示还独立检查 Gazebo 位姿。应用从轮式反馈判断，不能由此排除整车外力滑动。

### 许可、执行阶段和 ROS 终态

```mermaid
stateDiagram-v2
    [*] --> Disabled
    Disabled --> Ready: 启用成功
    Ready --> Disabled: 禁用或健康失效
    Ready --> Preparing: 接受唯一 Goal
    Preparing --> Moving: 下游接单
    Moving --> Verifying: 下游成功且错误码为零
    Verifying --> Ready: 新样本到位并停稳，SUCCEEDED
    Preparing --> Stopping: 取消、撤销或失败
    Moving --> Stopping: 取消、撤销或失联
    Verifying --> Stopping: 取消、撤销或超时
    Stopping --> Disabled: 已停稳，CANCELED 或 ABORTED
    Stopping --> Locked: 停止超时，返回 STOP_UNCONFIRMED
    Locked --> Disabled: 旧目标终止且新样本停稳
```

1. **接单。** 单线程执行器和默认互斥回调组按序处理。接单回调在任何等待前占用槽位。另一个请求立即拒绝。上游 execute 通过 `await` 让出执行器，定时器检查异步 Future，没有在回调中再次 spin。
2. **发令。** 先确认受控空场、仿真硬件、观察者、健康结论、底盘及起点，并再次确认许可和任务身份。底层只调用 `/arm_controller/follow_joint_trajectory`。被动模式无发令路径。
3. **撤销。** 已接受客户端取消时走 CANCELED。服务禁用、时钟异常或失联先关闭许可，未接受上游取消时走 ABORTED。谁先进入终态或清理阶段，后来的事件就不能覆写这一决定。若先收到下游成功但还在 VERIFYING，客户端仍可取消。
4. **迟到与超时。** 正在等下游句柄时撤销，也继续追踪原 Future。若后来接单，只对该句柄发送一次取消。若未接单、明确拒绝或已收到下游终态，仍需要新的关节停止证据。无法确认时上游按协议结束，code 为 STOP_UNCONFIRMED，stop_confirmed 为 false。继续保留清理任务，直到旧目标确定不能继续且实测停稳。始终收不到应答时维持锁定，不自动重试。
5. **重置和退出。** 时钟回退清空观测、健康、身份查询和停稳窗口，旧任务只能清理。被动模式可原生重建。本次被动 reset 前后编号为 69 和 88。受控 reset 使仿真退出，按 A 的命令重新启动，等待重新就绪后再显式启用。Ctrl+C 触发撤销和有界清理。有任务时，清理完成后在退出时限内再留最多 0.2 单调秒，用于向客户端发送终态。强制杀进程或通信中断无法保证取消到达，需独立检查控制器。进程重启不会续跑旧目标。

### 边界与排障

| 现象或原因 | 先做什么 | 确认依据 |
| --- | --- | --- |
| `WAITING_OBSERVATION`、`DATA_STALE`、`UNSYNCED` | 查 `ros2 topic info /embodiedos/monitoring/observation --verbose` | 唯一 C++ 发布者，时间戳、有效位和同步恢复 |
| `HEALTH_STALE`、`UNHEALTHY`、时钟异常 | 对照[监控故障表](monitoring.md)查项目汇总、TF 和时钟 | 三组新证据通过，健康等级为 0，仍须手动启用 |
| `CONTROLLER_UNAVAILABLE`、`SIMULATION_UNVERIFIED` | 查 `ros2 control list_controllers`、`ros2 param get /robot_spawn world` | 四个控制器 active，唯一 EmbodiedBotSim active，受控 empty_world |
| `BASE_MOVING`、`ARM_NOT_STABLE`、`UNSUPPORTED_START` | 检查关节与里程计及是否有其他操控端 | 连续新反馈满足阈值，起点合格 |
| `CHILD_REJECTED`、`CHILD_ABORTED`、`CHILD_PREEMPTED`、`CHILD_ERROR` | 查看 C 中两个 UUID 与下游结果 | 区分未接单、中止、外部抢占及结果错误。控制器未提供抢占标识时只能按其实际终态分类 |
| `ACCEPT_TIMEOUT`、`EXECUTION_TIMEOUT`、`STOP_UNCONFIRMED` | 查 `ros2 topic echo /arm_controller/follow_joint_trajectory/_action/status` 和关节速度 | 按旧 UUID 确认终态及新样本停稳，未确认前不再发令 |
| `CONTROL_BUSY`、重复 API | 结束自己的旧客户端或旧 API，检查域与进程 | 每个本机域一个应用发布者，任务槽空闲 |

Task 05 的 keyboard、base、arm、gripper、combined 均保留为独立调试工具。应用启用及清理期间持有它们共用的本机互斥锁。应用未代理底盘，夹爪的受管入口是 `/robot/set_gripper_width`。直接发布 `/cmd_vel`、直接调用机械臂或夹爪的标准 Action 仍可能绕过许可。不要将这些入口与应用实验混用。

## 6. 参数、生成与复测

所有应用参数都在启动时生效。默认值见 [robot_api.launch.py](../ros2_ws/src/embodied_tools/launch/robot_api.launch.py)，使用 `ros2 launch embodied_tools robot_api.launch.py --show-args` 可查看。示例 `state_hz:=5.0` 将周期发布改为 5 Hz，状态切换仍立即发布。

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `mode`、`use_sim_time` | controlled、true | 也支持 passive，固定使用仿真时钟 |
| `state_hz` | 10.0 Hz | 正常状态打包频率，上限 25 Hz |
| `observation_timeout_s` | 0.35 | 本机单调秒，内部观测失联上限。另检查源有效截止时间 |
| `health_timeout_s` | 1.5 | 健康接收间隔上限，单调秒。同时限制源年龄，仿真秒 |
| `clock_timeout_s` | 0.8 | 单调秒，复用 ClockWatch 识别时钟停发和停滞 |
| `settle_s` | 0.25 | 仿真秒，机械臂稳定窗口 |
| `discovery_timeout_s` | 2.0 | 单调秒，已接单但发令前轨迹服务消失时的发现上限 |
| `accept_timeout_s` | 2.0 | 单调秒，等待下游接单上限 |
| `execution_timeout_s` | 20.0 | 从下发起计算的单调秒，包含接单、执行和最后验收 |
| `stop_timeout_s` | 3.0 | 从中断起计算的单调秒，停止确认上限 |

应用对 `/robot_spawn/get_parameters` 和 `/controller_manager/list_hardware_components` 做只读异步核验，约 1 Hz，请求超过 1.5 单调秒失效，身份结论最多保留 2.5 单调秒。手动降低仿真速率会增加同一条轨迹消耗的单调时间，诊断和清理的倒计时不会随之冻结。

### 接口怎样生成

[接口包 CMake](../ros2_ws/src/embodied_interfaces/CMakeLists.txt)用 `rosidl_generate_interfaces` 注册消息、服务和两种动作。[package.xml](../ros2_ws/src/embodied_interfaces/package.xml)声明生成器、运行时、类型依赖与接口包组。生成器把字段转换成 C++ 头文件、Python 类和 ROS 序列化支持。`.srv` 的分隔线上下是请求和响应，`.action` 的两条分隔线依次划出目标、结果和反馈。

可在仓库根目录先只生成类型。修改契约后完整构建，重新加载环境并重启两端，避免旧消费者继续使用旧布局。

```bash
scripts/build.sh --packages-select embodied_interfaces
scripts/build.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 interface show embodied_interfaces/msg/RobotState
ros2 interface show embodied_interfaces/srv/GetRobotStatus
ros2 interface show embodied_interfaces/action/MoveToPreset
/usr/bin/python3 -c 'from embodied_interfaces.msg import RobotState; print(RobotState().health_level)'
```

C++ 中 `#include "embodied_interfaces/msg/robot_state.hpp"` 引入 `embodied_interfaces::msg::RobotState`。Python 从 `embodied_interfaces.msg` 导入相同类型。实际跨语言链路是 C++ 发布 `observation`、Python 订阅并创建带许可的公开消息。修改接口时先明确哪些消费方会受到字段、单位和时间含义变化的影响。

### 测试证据与阅读顺序

先退出手动仿真和监控。完整回归执行 `PYTEST_ADDOPTS=-s scripts/test.sh`。只核对某一层时，在已加载工作空间的终端运行下面对应的一条命令。

```bash
ros2_ws/build/embodied_core/test_monitor
/usr/bin/python3 -m pytest -q ros2_ws/src/embodied_tools/test/test_interfaces.py
/usr/bin/python3 -m pytest -q ros2_ws/src/embodied_tools/test/test_preset.py
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_tools/test/test_robot_api.py
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_simulation/test/test_robot_api_sim.py
```

- [C++ 校验测试](../ros2_ws/src/embodied_core/test/test_monitor.cpp)验证部分更新、同一时刻的重复轴与旧缓存，测试输入不进实际机器人话题。
- [协议故障实验](../ros2_ws/src/embodied_tools/test/test_robot_api.py)在独立域中使用专用的 `/fixture/*` 话题和服务，启动真正的应用进程与可控的 FollowJointTrajectory 服务器。实验覆盖两客户端竞争、接单迟到、超时、抢占、错误结果、控制器失效、停止拒绝、时钟回退和取消竞争。即使下游假报成功，没有位移仍会超时。
- [无图形集成](../ros2_ws/src/embodied_simulation/test/test_robot_api_sim.py)使用实际控制器和原始关节反馈。跟踪下游 UUID、比对 Gazebo Link、测试三轮往返、取消、禁用、应用断流、暂停、受控退出、被动原生 reset 和进程重启。没有向正常关节、里程计、时钟或 TF 话题写入伪数据。

接入[整机传感器](sensors.md)后，用观测自身的 `header.stamp` 和 `frame_id` 查询对应时刻的 TF，按时间差匹配关节、里程计及各自有效期。应用打包时间用于追踪处理延迟。碰到时钟回退先清除跨周期关联，不能把上个世界的结果接到新的测量上。

可继续对照 [ROS 2 接口格式](https://design.ros2.org/articles/legacy_interface_definition.html)、[Action 的状态与取消协议](https://design.ros2.org/articles/actions.html)、[Jazzy 的自定义 Action](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Creating-an-Action.html)和[轨迹控制器](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。
