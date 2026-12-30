# Task 12 · 从夹爪到位到方块落稳

先看两个都以控制器成功结束的闭合动作。一次开口停在 59.999 mm，另一次停在 59.400 mm。前者有双侧接触，后者没有。即使前者此时也还没有离桌。要回答“抓起来了吗”，必须继续看试抬期间方块最低点和支撑接触的变化。

![实夹与空抓实测。以闭合开始对齐，标出试抬、转运、下降、释放、撤离和验证](pick_trace.svg)

图中几何高度来自离线评测器，开口来自机器人实测。空抓没有物体高度，曲线在任务拒绝后结束。原始轮次是 `trial-c448db8acd/1` 与 `empty-44dc392925/1`，详见[结果索引](pick_results.json)。

## 1. 先把物体、手和桌面放进同一坐标系

长度用 m，角度用 rad，时间默认用仿真秒。下文算例换算成 mm。`T_A_B` 将 B 系齐次列向量变到 A 系，`@` 从右往左作用。P 是停稳的 `base_footprint`，B 是 `arm_base_link`，O 是方块中心，C 是 `grasp_frame`，F 是 `tool0`。P 与本轮世界初始对齐。B 在 P 中平移 (−60, 0, 155)，轴平行。TCP 在 F 的 +X 方向 77.5 mm 处，随手腕转动，与开口无关。闭合轴是工具 Y。详见[运动学和指垫](arm_kinematics.md)。

[原实验室](planning_scene.md)的方块在 (480,100) mm。竖直手腕的水平距离约 549 mm，超过两段 200 + 225 mm 的跨度。保留默认 `pick_layout:=off`，只在[启动夹具](../ros2_ws/src/embodied_simulation/launch/simulation.launch.py)加载 `cube` 或 `empty` 时重排已有模型。工作台长边沿 X，中心 (0,−515,140)，尺寸 1100×540×50，台边与轮胎外缘相隔 12.5 mm。圆柱保留为障碍物。空抓仅在创建世界前移除物理方块。两种情况给控制程序同一份 [pick.yaml](../ros2_ws/src/embodied_simulation/config/pick.yaml)，控制端只知道启用抓放。

- 方块边长 60，质心在中心，质量 0.12 kg，三个主惯量均为 7.2×10⁻⁵ kg·m²。沿用 SDF 碰撞盒、默认接触材料和掩码，无辅助关节。DART 步长 1 ms，重力 −9.81 m/s²。出生中心 z=200，自然下落 5。单轮起始实测 z=194.99922，底面相对桌面 −0.00078，姿态偏差、初始线速度及角速度在记录精度下为零。
- 源中心 (40,−315,165+30)，托盘原点 (−155,−345,165)，盘内 220×160。底板上表面 175，边沿顶面 215。目标中心 (−155,−325,175+30)，相对托盘 XY 为 (0,20)。方块在盘内四边最小余量 80−20−30=30。
- `T_O_C_grasp` 的平移为 (0,0,14)，旋转为 `Rz(−π/2) Ry(π/2)`。工具 +X 朝下，+Y 沿 P 的 +X。每指碰撞盒 75×12×26，局部内表面中点 (37.5,∓6,0)。接近终点 TCP 高 209，最低指尖 171.5，离桌 6.5。净宽 76 留每侧 8，张开外半宽 38+12=50 小于盘内半宽 110，另一轴 20+13=33 小于 80。放置时最低指尖 184.5，离底板 9.5。

```text
T_B_O_start = inverse(T_P_B) @ T_P_O_start
T_B_C_pick  = T_B_O_start @ T_O_C_grasp
T_C_O_hold  = inverse(T_B_C_at_close) @ T_B_O_est_at_close
T_B_C_place = T_B_O_goal @ inverse(T_C_O_hold)
```

[Recipe.targets](../ros2_ws/src/embodied_tools/embodied_tools/pick_path.py) 在 P 中做等价计算。闭合时按实测关节 FK 更新 C，以初始已知中心估计 O，假定夹紧前方块没有滑动。沿指面滑动、初始定位误差和挤压偏移均可能传到放置点。评测的实测偏差不回写目标。

| 工具位置 | P 中 XYZ，mm | 计算依据 |
|---|---|---|
| 预抓、接近终点 | (40,−315,269) → (40,−315,209) | 沿 −Z 60，终点在 B 中为 (100,−315,54) |
| 试抬 | (40,−315,249) | +40，停留 1.1 s |
| 提高、横移 | (40,−315,284) → (−155,−325,284) | 底面 240，越过盘沿余 25，指尖更高 |
| 放置、撤离 | (−155,−325,222) → (−155,−325,279) | 名义静置 TCP 219，外加释放间隙 3，放置在 B 中为 (−95,−325,67)，撤到静置高度上方 60 |

## 2. 谁可以驱动机器人

本仓库操作链在 `embodied_tools`，沿用其单线程 RobotApi 和异步子目标，不新建重复的操作包。环境为 Ubuntu 24.04.4 WSL2、系统 Python 3.12、ROS 2 Jazzy、Gazebo Harmonic Sim 8.15.0、gz_ros2_control 1.2.20、Joint Trajectory Controller 4.43.1、MoveIt 2.12.4。以下限定在隔离的本机仿真。

```mermaid
flowchart LR
  K[已知位姿和尺寸] --> R[RobotApi 和 Pick]
  K --> S[SceneManager 唯一场景写入者]
  R -->|请求几何切换| S
  S <-->|应用和读回| M[MoveIt Planning Scene]
  M --> F[本地 FCL 与轨迹检查]
  F --> R
  R -->|受管 Action| A[ros2_control]
  A --> G[Gazebo 物理世界]
  G -->|机器人关节和里程计| R
  G -->|接触位和时间戳| R
  G -->|仅静态环境与底盘核对| S
  G -->|原始姿态与物体接触对| E[独立只读观测进程]
  E --> J[退出后评测]
  R -->|阶段时间与在线结果文件| J
```

| 入口或来源 | 职责与复用 |
|---|---|
| `/clock`、`/joint_states`、`/odom`、`/tf`、`/tf_static`、`/robot/state` | Task 09 的关节、基座、TF、停车与新鲜度检查。启动未启用，首轮还要求臂近零、合爪、无接触 |
| `/robot/set_enabled`，`std_srvs/srv/SetBool` | 显式授权。撤权由 RobotApi 传播给当前子目标和规划器。实验室封锁旧预设和直接开爪接口 |
| `/robot/pick`、`/robot/scene`，`embodied_interfaces/srv/ManageScene` | 前者负责阶段、状态和报告。后者显式同步和读回。`lab_world.World.receive` 和 `Commands.read` 在抓放模式过滤动态目标，静态环境继续核验，`Pick.nominal` 依据已知输入创建唯一 cube |
| `/get_planning_scene`、`/apply_planning_scene`、`/monitored_planning_scene` | Task 11 场景来源、对象集合、ACM、附着和版本验证。重启后仅在撤权显式同步时有界等待来源被发现 |
| `/arm_controller/follow_joint_trajectory` | Task 10 的 PlanTask 再验当前起点、场景、轨迹和到期时间，经 PresetTask 下发 FollowJointTrajectory。move_group 不下发运动 |
| `/gripper_controller/gripper_cmd` | CheckedWidth 复用 WidthTask 和 ParallelGripperCommand，左指位置接口，右指通过仿真插件联动。DART 原生 mimic 有限制 |
| Gazebo `/pick/contacts` | [PickContacts::PostUpdate](../ros2_ws/src/embodied_simulation/src/pick_contacts.cpp) 只读 ContactSensorData。`Pick.receive` 入队，`tick` 顺序消费 |
| Gazebo `/world/manipulation_lab/pose/info` 与 `/world/manipulation_lab/model/cube/link/cube_body/sensor/touch/contact` | [record](../scripts/pick_evaluation.py) 单独订阅，包含机器人、两指、托盘、方块与接触对。任务退出后 `evaluate` 才读取文件 |

## 3. 一轮怎样推进和停止

```mermaid
flowchart TD
  A[CHECK 停车与预检] --> B[PRE_GRASP 开爪到上方]
  B --> C[APPROACH 直线下降]
  C --> D[CLOSE 小步闭合]
  D -->|空抓| X[撤销接触许可并停机]
  D -->|单侧或不明| Y[停止并保留现场]
  D -->|双侧且指距稳定| E[TEST_LIFT 带候选载荷试抬]
  E -->|试抬失败或持物取消| Y
  E -->|抬升实测与接触保持| F[TRANSFER 提高并横移]
  F -->|失去接触或撤权| Y
  F --> G[LOWER 下降]
  G --> H[RELEASE 静止开指]
  H -->|释放未知或无支撑| Y
  H -->|脱离且底板支撑| I[RETREAT 撤离回零]
  I --> J[VERIFY 核对场景并结束]
  J --> K[已释放 待独立评测]
```

1. `Pick.command` 给整轮分配 UUID 并占用规划器，子动作只占当前执行槽。预览在本地副本推演，不能直接下发。执行前重新检查，单步的 `next` 必须匹配 ID 与阶段。每轮只准一次运动任务，失败后同一世界也不能重新启用。每段等 Action 终态、关节到位和实测停止。规划预检上限 20 s，阶段 40 s，单步等待 60 s，超时用单调时钟。
2. 自由空间到预抓和回零使用受检关节路径，其余运动沿直线，以五次时间曲线采样俯抓解析 IK。接近、试抬与下降限速 32 mm/s，其他直线 85 mm/s。采样间隔至多 40 ms，关节跳变不超过 0.04 rad。检查 JTC 插值、终点、限位、FK 误差 ≤0.5 mm 和 ≤0.002 rad、碰撞与手指开合扫掠。路径检查含 10 和 5 ms 采样。截断路径拒发。没有 OMPL 搜索重试，离散检查仍有采样间隙。
3. 同步版本 1，闭合前版本 2 仅放行方块与两指。夹持候选成立后版本 3 从世界移除，几何附到固定 `gripper_link`，touch_links 仅两指，恢复原 ACM。试抬已计入载荷。规划副本上移 0.5 mm 避免支撑相切误报，未豁免桌面或托盘壁。真实方块全程受重力、接触和摩擦影响。
4. 臂停稳才松手。指距恢复、两指无接触和底板支撑连续成立后，从估计位姿扣除 3 mm 落差，版本 4 恢复唯一世界方块，读回后撤离。手臂回零，保留开爪。未知释放保持不确定状态，禁止猜测落点和盲退。正常结束仅报 `RELEASED_PENDING_EVALUATION`。
5. 取消或撤销许可会停止推进，等待下游终态与停稳。持物时不补发开爪、保夹或回零命令。记录 `reason`、`commands`、`possible_load`、`scene_trusted`、`stopped` 后冷启动恢复。命令超时先查状态，不能重发。任何控制器直连客户端都可能绕过应用许可，因此只用独占域。

## 4. 怎样从曲线判断

左指关节 L、右指 R 均为向外行程，净开口 W=L+R。极限 80 mm，单指每步最多 2 mm。目标 59.4 mm 给左指 0.0297 m。控制器单关节容差 0.4 mm，`allow_stalling=false`，`stall_timeout=1.0` s。没有经过验证的夹持力测量或力上限，不能从命令字段推断牛顿数。没有调高摩擦或减轻方块。

| 单轮 E1 | 实夹 | 空抓 |
|---|---:|---:|
| 最后一个子目标 Action 状态 | 4，reached=true，stalled=false | 4，reached=true，stalled=false |
| Action 回包采样 W，mm | 59.9866 | 59.5720 |
| CLOSE 结束 W，mm | 59.9988 | 59.4000 |
| 接触位、下一步 | 3，允许带载试抬 | 0，EMPTY，撤权 |

实夹闭合从 21.376 s 开始，约 0.672 s 后首次在任务采样中看见双指接触，开口采样仍有约 60.823 mm。关节和接触消息有不同时间戳，此时只可初步区分。22.401 s 才结束闭合。左指到 30 mm 与目标差 0.3 mm，仍在控制器容差内。单侧接触也曾短暂出现，不能用第一帧做决定。

原生 `touch/contact` 有接触才发，物理步 1 kHz。只读插件将每 10 步内出现的接触合并成 100 Hz 带戳心跳，1 左、2 右、4 托盘底、8 意外接触、16 数据缺失。0 表示该窗口未检测到指垫或底板接触方块。约束包括源帧间隔 ≤80 ms，仿真年龄 ≤120 ms，单调年龄 ≤200 ms。重复时间戳不更新。闭合需双侧连续 180 ms 且末端实测指距在 60±0.5 mm，持物全程继续查两者。试抬 FK 位移 40±1 mm 并保持 1.1 s。局部接触无法排除沿指面滑动。

独立评测用实测左右指垫内表面重建工具，以试抬起点为参考计算相对平移与旋转。姿态时间严格递增，最大间隔小于 80 ms，底盘漂移小于 1 mm。将方块八角逐帧变到世界系取最低点，再变到托盘系算最小边距。

- 转运前 1.06 s 内须有至少 1 s 连续离桌 ≥30 mm、波动 <1 mm。搬运含下降的离桌高度 >8 mm，双侧接触证据间隙 <35 ms，核对无意外接触，最大相对滑移 <3 mm、转角 <3°。
- 回零后至少 2 s 物体离手 >100 mm，盘内净余量 >2 mm，底面与盘底误差 <1 mm，仅有底板支撑，中心三维误差 <10 mm。差分线速度 <3 mm/s，角速度 <0.03 rad/s。记录缺失不能认定成功。
- E3 实测从 22.401 s 试抬，27.490 s 开始搬运，35.701 s 下降，41.947 s 松开，42.958 s 撤离，51.939 至 54.242 s 在线验证。试抬保持最低 39.9996 mm，峰值 74.9999 mm，最大滑移 0.02663 mm、约 0.0000024°。最终中心 (−154.240,−325.027,205.000) mm，余量 30.027 mm，静置记录 2.384 s，线速度和角速度在记录精度下为零。

## 5. 从仓库根目录复现

使用干净 Bash 和系统 Python，先构建。测试脚本包含其他独立仿真，等它退出再开始实验。

```bash
scripts/setup_env.sh
scripts/build.sh
scripts/test.sh
```

所有终端先执行下列环境命令。不要同时运行不同实验、批测、回放或其他控制客户端。脚本模式会独立选域，默认 221，五轮用 221 至 225。只在本机隔离且空闲的域中测试。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
```

### 自动实验，每条命令单独冷启动并退出

```bash
/usr/bin/python3 scripts/pick_bench.py preview
/usr/bin/python3 scripts/pick_bench.py trial --execute --bag
/usr/bin/python3 scripts/pick_bench.py empty --execute --bag
/usr/bin/python3 scripts/pick_bench.py steps --execute
/usr/bin/python3 scripts/pick_bench.py online --execute
/usr/bin/python3 scripts/pick_bench.py cancel-approach --execute
/usr/bin/python3 scripts/pick_bench.py cancel-hold --execute
/usr/bin/python3 scripts/pick_bench.py revoke --execute
/usr/bin/python3 scripts/pick_bench.py five --execute
```

`preview` 仅同步和试算。`steps` 在每个等待点提交当轮下一步。`online` 不启动独立观测器。空抓与取消实验按预期拒绝时 `control_ok=true`，整轮 `accepted=false`。`five` 开始和每轮前后核对源码及配置摘要，每轮新建随机 Gazebo 分区，检查空域、IDLE、初始同步版本 1、差异为空。每轮分别启用并检查停稳与撤权，失败就中断，保留已写出的记录。

### 手动模式，终端 A 与 B 并行，C 仅观察或取消

三个终端还要一致执行以下命令。

```bash
export ROS_DOMAIN_ID=104 GZ_PARTITION=eos12_104
```

终端 A 先检查两个列表均为空，再启动。若被占用，换一组空闲编号，所有终端一起改。默认无图形界面。可选 `gui:=true use_rviz:=true` 需图形环境，本次未验收 GUI。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab use_moveit:=true use_sensors:=false pick_layout:=cube
```

待监控就绪，终端 B 启动客户端。

```bash
ros2 run embodied_tools pick session --output data/runs/task12/manual
```

以下是 `pick>` 提示符中的命令。逐条输入。`status` 初始 IDLE，`sync` 时仍禁用，`show` 应看到 `diff` 为空。`preview` 返回 PREVIEW 后再启用。`step` 执行 CHECK 和 PRE_GRASP，之后每次 WAITING 才输入一次 `next`。不要无人看管地停在持物阶段。若要自动一轮，把 `step` 和八个 `next` 一起换成一条 `run`。

```text
status
sync
show
preview
enable
step
next
next
next
next
next
next
next
next
status
report
disable
quit
```

终端 C 可只读检查。Gazebo 的接触位 0 可能在 Protobuf 文本中省略数值，仍应有递增时间戳。原生单指话题在接触时才有输出。

```bash
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
ros2 control list_controllers
ros2 run embodied_tools pick status
gz topic -e -t /pick/contacts -n 2
gz topic -l | grep /touch/contact
```

若 B 正在运行，C 可以按当前 ID 取消。第二条命令可独立撤销许可，第三条查询终态，第四条保存报告。不要将关闭终端当作停止确认。

```bash
ros2 run embodied_tools pick cancel
ros2 run embodied_tools pick disable
ros2 run embodied_tools pick status
ros2 run embodied_tools pick report
```

**复位** 先保存报告，确认下游已终止、`stopped=true`、机器人状态 `enabled=false` 且 `execution_state=IDLE`。若未确认或怀疑仍持物，保持撤权并保留现场，不进行下一轮。正常退出 B 用 `quit`，A 用 Ctrl+C，等该进程组退出。再次确认域和分区为空，再从 A 开始，或直接运行上面的 `preview` 冷启动检查。重建进程会丢弃旧句柄、回调与世界，新的会话不接受旧编号。中断后重建的场景不计为该轮恢复成功。

## 6. 看结果与回放

脚本第一行输出批次目录和 SHA-256。`results.jsonl` 每轮一行，`config.yaml` 保存布局，轮次子目录中 `scene.json` 为初始读回，`simulation.log` 为启动与控制日志，`online.json` 中 `stages` 记录起止仿真秒，`commands` 记录控制器与场景交接，`samples` 各列为仿真秒、阶段、净宽 m、接触时间、接触位、六个臂角 rad。`observer.log` 和 `physics.json.gz` 分别为独立进程日志与原始测量。`frames` 按时间、底盘、左指、右指、托盘、方块排列，位姿为 XYZ 与 XYZW 四元数，`contacts` 为时间和与方块接触的碰撞体。`--bag` 另录观测。大文件在被 Git 忽略的 `data/runs/task12`，仓库文档保留小型索引和曲线。

```bash
/usr/bin/python3 - <<'PY'
from pathlib import Path
import json
for path in sorted(Path('data/runs/task12').glob('*/results.jsonl')):
    for line in path.read_text().splitlines():
        row = json.loads(line)
        print(path.parent.name, row['round'], row.get('run_id'), row.get('online'),
              row.get('physical'), row['accepted'], row.get('error') or row.get('reason'))
PY
/usr/bin/python3 -m json.tool docs/pick_results.json | less
```

**只读回放** 先结束所有启动与控制进程。以下从本机最近一次有录制的成功场景和空抓场景依次回放。新工作区先执行两条带 `--bag` 的实验。只允许六个观测话题 `/clock`、`/tf`、`/tf_static`、`/robot_description`、`/joint_states`、`/odom`，不启动控制器。回放不含独立物体测量，比较高度请看上图或同目录物理数据。

```bash
(
  set -e
  export ROS_DOMAIN_ID=110 GZ_PARTITION=eos12_replay_110
  test -z "$(ros2 node list --no-daemon --spin-time 2)$(gz topic -l)"
  for mode in trial empty; do
    bag=$(ls -td data/runs/task12/"$mode"-*/1/bags/embodied_* | head -1)
    test -d "$bag"
    ros2 run embodied_bringup observation_bag play --arm-only "$bag" --rate 1
  done
)
```

### 实测清单 · 2026-12-30

下表路径相对 `data/runs/task12/`。E1、E3、E5 为开发实验，早期行缺少的字段直接从同轮在线报告提取。使用最终版评测器重读全部 11 轮物理文件，结论一致。不同阶段的开发配置摘要分别保留。E4 仅统计固定配置的正式批次。

| 实验 | 结果 | 路径与证据 |
|---|---|---|
| E1 实夹与空载 | PASS | `trial-c448db8acd/1` 和 `empty-44dc392925/1`。空抓 16.987 s 后在 CLOSE 拒绝，无 TEST_LIFT |
| E2 单步 | PASS | `steps-5152aaf3f3/1`，44.187 s，保持 1.055 s，完成放置。`manual/session.log` 另有交互预览和八次 WAITING，手动轮未开评测 |
| E3 完整单轮 | PASS | `trial-c448db8acd/1`，47.299 s，放置误差 0.761 mm。`debug/online.json` 关闭评测器也走到 VERIFY，物理结果 NOT RUN |
| E4 正式连续五轮 | PASS | `five-4583f5b8c7/results.jsonl`，唯一正式批次，5/5，无重抓 |
| E5 异常 | PASS | `cancel-approach-12463dc751/1`、`cancel-hold-4736585cf6/1`、`revoke-99fd365087/1` 的命令结果和物理文件。另有测试替身，见下文 |
| E6 观测回放 | PASS | E1 两目录下 `bags/` 与 `replay.log`，时钟分别 50473 和 19226 条，白名单计数与晚加入 TF 均通过 |

正式 SHA-256 为 `0b9574de10d59099309ca76dd04516cef598b9278264f5f1e74adf4f65a0fae7`。覆盖 `ros2_ws/src` 和 `scripts` 下 YAML、SDF、Xacro、Python、C++ 源文件与 SRDF，系统二进制版本另见第 2 节。每轮闭合末端约 59.999 mm 且接触位 3，释放末端 76 mm 且接触位 4。五轮底盘实测平移漂移在记录精度下为零，最大相对转角小于 0.000003°，搬运含最后下降的最小离桌间隙约 13 mm。

| 轮 / ID 前缀 | 用时 s | 试抬 mm / 保持 s | 最大滑移 mm | 中心误差 mm | 静置 s | 在线 / 物理 / 验收 |
|---|---:|---:|---:|---:|---:|---|
| 1 b4690ec8 | 46.170 | 39.9996 / 1.055 | 0.026631 | 0.760838 | 2.329 | 待评测 / PASS / PASS |
| 2 2731cf29 | 48.461 | 39.9996 / 1.054 | 0.026631 | 0.760783 | 2.346 | 待评测 / PASS / PASS |
| 3 bd3626dd | 45.815 | 39.9995 / 1.054 | 0.026631 | 0.760836 | 2.346 | 待评测 / PASS / PASS |
| 4 8b4aa39a | 45.875 | 39.9996 / 1.041 | 0.026631 | 0.760841 | 2.365 | 待评测 / PASS / PASS |
| 5 6618481d | 45.952 | 39.9996 / 1.038 | 0.026630 | 0.760840 | 2.344 | 待评测 / PASS / PASS |

**首次带载调试失败** 见 `debug/CLOSE.json`。闭合后 TEST_LIFT 的 FCL 检查报告 `base_link/cube`，阻止下发。原来 Payload.verify 在比较坐标系时写回了读回消息。改为深拷贝后再比较，增加附着帧回归测试。修正后载荷起始与桌板规划间隙约 0.499 mm。只改读回副本，保留碰撞检查。

**停止证据** 接近中取消、持物中取消、持物中撤权的控制器状态均为 5，`stop_confirmed=true`，墙钟耗时分别为 0.347、0.346、0.398 s。后两轮峰值离桌 12.359、10.922 mm，撤权后继续只读采样 1.28、1.24 s，双指接触仍在，测得下降量均为 0 mm。短窗口不能保证长期保持。三轮整轮验收均为 false。

**超时和重启实测** 在另一隔离新世界中，手动命令运行到 `step` 后保持空爪预抓姿态，不输入 `next`。旧会话的继续、取消和重复启动均被拒绝。等待 60.070 s 后得到 `PLAN_TIMEOUT`，下游两条命令均已停稳，`enabled=false`，`execution_state=IDLE`，没有进入接近段。见 `timeout/check.log`、`timeout/online.json` 和 `timeout/simulation.log`。本轮只验证退出行为，未计入物理成功数。

### 回归与验收边界

```bash
/usr/bin/python3 -m pytest -q ros2_ws/src/embodied_bringup/test/test_pick.py
(
  cd ros2_ws
  colcon test --packages-select embodied_description --return-code-on-test-failure
  colcon test --packages-select embodied_bringup --return-code-on-test-failure --ctest-args -R '^(pick|planning_scene)$'
  colcon test-result --verbose
)
```

Task 09～11 的 arm_geometry、arm_lab、planned_path、moveit、scene_geometry、planning_scene 均有通过记录。基线 arm_lab 退出曾超时，隔离重测和随后全量运行通过。`scripts/test.sh` 全量执行中 TF 的 test_demo 一次超时，场景恢复时监视来源尚未发现，两个用例被 pytest 和 CTest 各计一次。前者原样重跑描述包通过，后者修正首次发现等待后重测通过。心跳 4/4 单独通过。[Task 12 测试](../ros2_ws/src/embodied_bringup/test/test_pick.py) 11 项通过，含单侧、缺失、过期、断流、失去夹持、截断轨迹、重复与过期命令、释放条件和附着帧。故障替身只覆盖判定分支，未在 Gazebo 中人为制造掉落或破坏传感器。远端 CI、GUI 观察、真机、随机布局均未运行。

本次 `setup_env.sh` 依赖检查、`build.sh` 的 8 个包通过。最后 `colcon test-result --verbose` 为 138 项、0 错误、0 失败、0 跳过。这是分组复测后工作区的结果，CTest 包装项会随筛选改变。原始记录保留在 `data/runs/task12/regression/`，包括 `base`、`basearm`、`setup_end`、`build_end`、`regression`、`desc`、`scene`、`unit_end`、`pick_end` 和 `agg_end`。

| 项目 | 结论 | 复查命令或实验与证据 |
|---|---|---|
| A01 交接 | PASS | `scripts/test.sh` 和上文分项复测，`regression/` |
| A02 动态方块 | PASS | E3 的 `physics.json.gz`，落稳高度和支撑转换 |
| A03 指距和保持 | PASS | E1 原始 Action、E5 被动保持窗口。力上限未测 |
| A04 位姿与净空 | PASS | `test_pick.py::test_vertical_and_release` |
| A05 入口与互斥 | PASS | `preview-ffd74728be/1/online.json`、`manual/session.log`、E2、E3 |
| A06 路径一致性 | PASS | `test_partial_path`、`test_moveit.py`、E3 各段 `commands[].result.identical` |
| A07 空抓 | PASS | E1 `empty` 的 `CLOSE`、`EMPTY`、`ABSENT` |
| A08 试抬 | PASS | E2 的 `lift_tcp_m` 对照 `lift_mm` 和 `hold_s` |
| A09 载荷与滑动 | PASS | E4 各轮 `checks.tracking`、`clearance_mm`、`contact_pairs` |
| A10 释放与返回 | PASS | E4 各轮 `inside`、`settled`、`home` 动作结果 |
| A11 场景交接 | PASS | E3 `allow → attach → release`，`test_attached_readback` |
| A12 隔离 | PASS | `debug/online.json`、`manual/session.log`，控制能独立完成，关闭评测器的物理结论 NOT RUN |
| A13 重复性 | PASS | `five-4583f5b8c7/results.jsonl`，固定工况 5/5 |
| A14 失败退出 | PASS | E5 实测取消和撤权、`timeout/check.log` 实测超时，`test_guards`、`test_contact` 隔离故障判定 |
| A15 旧命令与回归 | PASS | `test_planning_scene.py`、`test_robot_api.py`、旧 ID 和时间戳拒绝、原预设与夹爪回归 |
| A16 回放与学习 | PASS | E6 两份 `replay.log`、曲线与本页命令。GUI 动画观察 NOT RUN |

## 7. 常见问题

在线命令在手动终端 C 中执行。失败后保存现场，用离线检查定位首个分歧，再按第 5 节退出并冷启动复测。以下辅助函数从已保存的单轮报告中读取证据，默认指向最近的 trial。查看其他轮次时可在当前 Bash 中把 `pick_dir` 设为对应子目录，如 `pick_dir=data/runs/task12/five-4583f5b8c7/1`。

```bash
pick_dir=$(ls -td data/runs/task12/trial-*/1 | head -1)
pick_read() {
  /usr/bin/python3 - "$pick_dir" "$1" <<'PY'
from pathlib import Path
import json
import sys
folder, key = Path(sys.argv[1]), sys.argv[2]
report = json.loads((folder/'online.json').read_text())
print(report['stage'], report.get('reason'), report.get('possible_load'))
if key == 'physics':
    for row in map(json.loads, (folder.parent/'results.jsonl').read_text().splitlines()):
        if row.get('run_id') == report['run_id']:
            print(row)
elif key in report:
    print(report[key])
else:
    for cmd in report['commands']:
        if cmd.get('stage') == key or 'event' in cmd:
            print(cmd)
PY
}
```

| 现象 | 第一条检查命令 | 关键观测与复测 |
|---|---|---|
| 手指穿透 | `pick_read CLOSE` | 分清单指目标和总开口，核对左右位置、碰撞盒及接触位。以 E1 两轮同条件复测 |
| 夹到桌面 | `pick_read APPROACH` | 工作台与指尖最近距离应约 6.5 mm，接触位 8 会中止。核对工具方向后先 preview |
| 堵转 | `pick_read CLOSE` | 看最后子目标 status、stalled、reached 与指距。先复测 empty 的空载行程，再做 steps，不放宽到位容差 |
| 弹飞或滑落 | `pick_read physics` | 核对 slip_mm、peak_mm、contact_pairs。先查几何和闭合量，再查质量材料与步长，用 steps 核对试抬 |
| 笛卡尔路径不完整 | `pick_read preview` | 找 INCOMPLETE_LINE、关节跳变或 IK 越界，先运行 test_partial_path 和 preview，禁止拼接缺段 |
| 试抬报桌面碰撞 | `pick_read TEST_LIFT` | 检查碰撞对、附着坐标系、规划间隙 0.5 mm。复测 test_attached_readback 和 steps |
| 托盘壁干涉 | `pick_read LOWER` | 核对盘底与盘沿、张开外半宽和 TRAY_CLEARANCE。复测 test_vertical_and_release 和 preview |
| 松手粘连 | `pick_read RELEASE` | 应为 76 mm、无手指接触、底板位 4 持续。未确认时保留现场，先验证 test_guards 再用 steps |
| 原位置方块重现 | `pick_read commands` | 只应有一次 attach 和 release，版本 3 后不允许自动同步原方块。复测 E3 并核对 phase=world |
| 重置后命令残留 | `ros2 run embodied_tools pick status` | 新世界应为 IDLE、空 ID，控制未启用。核对域与进程，重跑 test_guards 和冷启动 preview |
| 接触流中断 | `gz topic -e -t /pick/contacts -n 2` | 有效空载帧时间戳仍增加，16 表示组件缺失，断流查插件与分区。恢复后从 preview、empty 重测 |

## 8. 后续接口

Task 13 需要确定相机到机械臂基座的标定关系。Task 14 从图像和深度输出带时间戳、坐标系和可信度的物体位姿，用同刻 TF 转到 P 并检查新鲜度与误差，再替换 `Recipe.source` 的已知输入。Task 15 再把识别、分段执行、反馈和取消组织成视觉抓放 Action。接触门槛、几何复核和独立验收继续保留。本轮没有接入相机或训练模型。
