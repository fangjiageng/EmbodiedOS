# Task 15 · 用同一个请求抓取不同位置的红色方块

从仓库根目录开始。完整演示在独立的 Gazebo manipulation_lab 中运行。每次新建世界，底盘停稳，初始运动许可关闭。显式添加 `--execute` 后，试验客户端才会在静态场景同步后启用、发送一次请求、检查撤权和关闭本轮世界。不要在真机、共享实验室或已有同域实例上运行。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
/usr/bin/python3 scripts/visual_bench.py middle --execute
```

第一行输出本轮目录。`middle` 只对独立布置进程有意义。把它换成 `left` 或 `right`，Action Goal 始终是 `red_cube` 和 `right_tray`。要看取消，在新的独立世界中运行 `/usr/bin/python3 scripts/visual_bench.py middle --execute --cancel APPROACH`。

## 1. 桌面、视角和数据边界

[Task 14](object_perception.md) 的前桌观察位能看清目标，但最靠近的正式方块距 B 的水平距离约 585 mm。根据 [URDF](../ros2_ws/src/embodied_description/urdf/embodied_bot.urdf.xacro) 和 [down](../ros2_ws/src/embodied_tools/embodied_tools/pick_path.py) 的俯抓几何，上臂 200 mm、前臂至腕部 225 mm，水平投影之和最多 425 mm，还没扣掉高度差。直接在前桌执行会超出可达范围。

本任务选择 [Task 12](pick_and_place.md) 已做物理验证的右侧桌和托盘。在 `pick_layout:=visual` 中，仿真把唯一 RGB-D 光心固定在基座侧方，俯角 0.8 rad，朝向基座 +Y，640×480，15 Hz。这个外参对应模拟支架，未建造或验证真实支架。任务开始时手臂在 home，直接看到两处区域，无需先在未知物体上方运动。继续使用 60 mm 方块、平放、桌轴方向模 90°、最大偏角 2°、76 mm 开口和原来的俯抓偏移。侧桌源区域限制在 P 系 X 为 25 至 130 mm、Y 为 −360 至 −285 mm，并在此重新实测精度。Task 13、14 的腕部入口独立保留，其前桌精度没有移用到这里。

```mermaid
flowchart TD
    F[独立布置夹具] -->|只在静止时布置| G[Gazebo]
    G -->|RGB、深度、内参、时钟| V[side_observer]
    T[robot_state_publisher] -->|图像时刻 TF| V
    V -->|实时观测和质量| A[robot_api 中的 VisualPick]
    U[Action 客户端] <-->|Goal UUID、反馈、终态| A
    A <-->|写入和权威读回| P[MoveIt Planning Scene]
    A -->|约束轨迹与载荷副本| C[MoveIt FCL]
    C -->|完整路径检查| A
    A -->|同一个执行槽| D[PlanTask 和 CheckedWidth]
    D -->|当前子目标| J[ros2_control]
    J --> G
    G -->|关节、双指和托盘接触| A
    G -->|世界物理位姿、独立接触流| E[离线评测]
    A -->|已结束的请求记录| E
```

- [夹具](../scripts/visual_bench.py) 在空闲 ROS 域和对应的 `vp15_<域号>` 分区中创建仿真。颜色、摆放点和命名布局在这里。相机进程没有这些参数。主动抓取期间禁止重置物体。
- [视觉节点](../ros2_ws/src/embodied_perception/embodied_perception/side.py) 只发测量结果。沿用 Task 13 同时间戳配对、标定和 Task 14 双段 HSV、顶面几何、桌面支撑和投影一致性检查。`/camera/side_measurement` 是进程间的内部 JSON 观测，使用 std_msgs/String，队列深度 1。它不含运动许可或直接执行接口。
- [场景入口](../ros2_ws/src/embodied_tools/embodied_tools/lab_world.py) 继续接收 Gazebo 的整帧 Pose_V，在入队前剔除可移动目标的模型、链接、visual。运行时 SDF 同样移除目标。只用静态桌面、托盘、固定摆放的圆柱和机器人参考。机器人仍需核对停车、身份、时钟及场景一致性。专用实验室不允许其他任意障碍物。
- [已知模式](../ros2_ws/src/embodied_tools/embodied_tools/pick_task.py) 从 pick.yaml 的 start 构造 Recipe.source 并安装名义方块。视觉模式从 [visual_pick.yaml](../ros2_ws/src/embodied_simulation/config/visual_pick.yaml) 加载无 start 的 Recipe，只允许新观测建立 source。拒绝旧服务的 run、preview、step。同步时不预装方块，也不读评测结果。
- 运动路径由 Task 12 的解析俯抓 IK、关节插值和直线段生成。先在场景副本完整推演，再针对当前段实测起点重算，使用实际 JTC 样条复查、MoveIt FCL 碰撞检查与场景读回。move_group 不负责直接下发轨迹。每段在 [PlanTask](../ros2_ws/src/embodied_tools/embodied_tools/plan_task.py) 通过后才交给原控制器。
- [评测器](../scripts/pick_evaluation.py) 单独订阅 Gazebo 物体真实轨迹和接触对。它在请求结束后才把数据和在线阶段时间合并。在线组件没有评测结果订阅。未使用动态绑定、外力辅助或目标 TF。

## 2. 状态机和证据

```mermaid
flowchart TD
    N[请求] -->|参数合法、已启用、占槽成功| A[CHECK]
    N -->|被拒绝，无普通 Result| X[REJECTED]
    A --> B[OBSERVE → LOCALIZE]
    B --> C[SYNC_SCENE → PLAN]
    C -->|发令前发现移动，最多一次| B
    C --> D[PRE_GRASP → RECHECK]
    D --> E[APPROACH → CLOSE]
    E --> F[TEST_LIFT]
    F -->|持续双侧接触和实际抬升| G[TRANSFER → LOWER]
    G --> H[RELEASE → RETREAT]
    H --> I[VERIFY → FINISH]
    I -->|确认放置、确认停止| S[SUCCEEDED]
    Y[任何已接单阶段] -->|取消、撤权、超时、证据冲突| Z[阻止后续发令，取消所持子目标，核实停止]
    Z -->|接受取消| K[CANCELED]
    Z -->|业务失败或结果未知| L[ABORTED]
    Z -->|停止或载荷未知| M[锁定，保留现场]
```

协议对应 [ROS 2 Action 设计](https://design.ros2.org/articles/actions.html)，载荷管理参考 [MoveIt 场景接口](https://moveit.picknik.ai/main/doc/examples/planning_scene_ros_api/planning_scene_ros_api_tutorial.html)。实际消息以本机安装结果为准。

| 阶段 | 推进证据 | 中止示例 |
|---|---|---|
| CHECK | 许可、唯一任务槽、健康、时钟、控制器、双指、停车、有效场景 | DISABLED、NOT_HOME、SCENE_INVALID |
| OBSERVE、LOCALIZE | 请求后至少 3 个不同采集时刻，同时看到唯一方块与空托盘底板 | NO_RED、AMBIGUOUS、STALE_FRAME、TRAY_OCCUPIED_OR_OCCLUDED |
| SYNC_SCENE | 在 P 系安装唯一观测方块，权威读回、形状和姿态相符 | SCENE_CHANGED、APPLY_FAILED |
| PLAN | 包含开合与载荷的全程预演通过。实际张开后复算首段，再取新观测 | UNREACHABLE、JOINT_LIMIT、PATH_COLLISION |
| PRE_GRASP、RECHECK | 先到高 25 mm 的过渡点，竖直至预抓点，重看目标 | TARGET_MOVED、UNSTABLE |
| APPROACH | 重新绑定前侧面与三维位置，在控制器出口核对新鲜性，沿 −Z 低速下行 60 mm | 几何冲突、相机断流、TCP_MISMATCH |
| CLOSE | 只放开双指到方块的权限，实测开口接近 60 mm，两侧持续接触 | EMPTY、CONTACT_UNSTABLE |
| TEST_LIFT | FCL 已计入载荷，TCP 实测上升 40±1 mm，保持 1.1 s，低位再留 0.6 s 观察窗 | HOLD_LOST、LIFT_DISTANCE |
| TRANSFER、LOWER | 非接触区域避障、连续持物、开口不漂移，下降至底板上方 3 mm | GRIP_CHANGED、CONTACT_GAP |
| RELEASE | 确认张开、双指无接触、底板有支撑，恢复权限并移交临时世界物体 | RELEASE_UNCONFIRMED |
| RETREAT | 直线撤离后沿受检路径回到 home，持续监测支撑 | SUPPORT_LOST |
| VERIFY、FINISH | 空爪脱离、底板持续支撑，等待 2.3 s 后新拍三帧确认落区，再以新的关节和停车反馈确认停止 | PLACE_UNVERIFIED、STOP_UNCONFIRMED |

### 观测和计划失效

首次和复核均取新三帧。图像时刻由 RGB、深度、CameraInfo 的共同采集时间给出，TF 按同一时刻查询。侧视固定边的父帧为 arm_base_link，子帧为 side_optical_frame。每次核对标定版本、光心、姿态、发布源和会话。采集年龄与同机单调时钟分别设 250 ms 上限。正常 15 Hz 下三帧跨约 133 ms。三轴极差各不超过 0.9 mm。每次复核都和本计划所用锚点比较，闭合轴 X、横向 Y、法向 Z 分别允许 1.5、2、1 mm，避免逐帧小偏移逃过检查。显著移动在首段下发前最多重规划一次。新指令不能继承旧计划编号。已移动到物体上方后不做自动重抓。

最后 60 mm 预计直线段时长 3.766 s。只有完整复核通过后，指垫或掌部进入视野才允许使用前侧面。程序仍要求同一帧有唯一红区，竖直面中间高度上的点能恢复左右边界和相机朝向一侧的深度。与原计划的侧面坐标差仍受 X、Y 阈值约束。缺帧、歧义、侧面丢失都中止。运动期间从发令出口最后一次有效拍摄起最多 5 s。控制器已到位后的静止确认仍检查侧面和数据新鲜性。离桌后不再用桌面检测器判定夹持。

每轮墙钟上限 145 s，每阶段最长 40 s，取帧一般 4 s，初始等待 5 s，测试屏障 12 s。控制器发现及接单分别 2 s，下游执行 20 s，停止确认 3 s。现场以新鲜关节速度和连续停车窗口判断，不累计暂停时重复时刻。场景同步或规划迟到时，令牌失效，旧结果无法进入控制器。

### 取消与后续处理

客户端只取消自己保存的 UUID。服务端先封住后续指令，再取消当前子句柄。下游尚未接单时，迟到的句柄只用于取消和等待终态。标准动作与子动作共用 robot_api 的单线程执行槽，等待 Future 期间控制器、停止请求和时钟继续调度。`attempt` 只在进入物理闭合阶段时计数。实际夹持状态与最终放置证据分开，撤离中取消仍保留 detached 事件，未获得新帧时 placement_status 仍是 UNKNOWN。

没有自动回零、松爪或复位。每轮接单后都使用一次性锁。持物中止保留附着状态，停止手臂，依赖控制器保持最后夹爪指令，不再发送新的开合命令。客户端断开不代表取消成功。另一个终端可随时撤销许可并检查状态。未确认停止时保持锁定。恢复方式为保留现场记录，关闭本次整个隔离世界并确认域和分区空闲，然后新建世界。仅重启客户端不解锁。重新启动服务端还必须通过空爪、home、触碰和无残留场景检查。

## 3. 从一个 UUID 看一次完整抓放

打开[精简记录](../data/examples/task15/results.json)，查找 `3c18644ef3b841ed9a1a9629422ab562`。这是中间起点的 ROS Goal UUID，也是本轮 trace_id 和 report.run_id。以下为仿真秒、毫米。下图叠加了检测结果，颜色用于区分几何区域。可对照原始 RGB 的[抓取前](../data/examples/task15/before.png)和[撤离后](../data/examples/task15/after.png)。

| 初见 | 预抓复核 | 接近中 | 撤离后 |
|---|---|---|---|
| ![初始定位](../data/examples/task15/observe.png) | ![重看](../data/examples/task15/recheck.png) | ![侧面跟踪](../data/examples/task15/approach.png) | ![托盘](../data/examples/task15/verify.png) |

1. **7.747 收到请求**。动作服务器已经占有唯一任务槽。此时还没有目标位置，抓取次数为 0。8.107 接受三帧，最新观测 `8701a640369d-8067000000` 的真实采集时刻是 8.067。红色方块中心在 B（arm_base_link）为 (119.315, −323.865, 40.406)。P（base_footprint）与 B 同向，`T_P_B` 平移 (−60, 0, 155)，得到 (59.315, −323.865, 195.406)。桌面高度 165，顶面约 225，规划使用的是中心。
2. **8.124 候选进入场景**。`T_P_O = T_P_B @ T_B_O`。工具旋转为 Rz(−π/2) Ry(π/2)，沿 O 的 +Z 偏移 14。用 `T_P_O @ T_O_G` 校验视觉给出的完整候选，并从同一个中心用 Recipe 重建等价 TCP，得到 (59.315, −323.865, 209.406)。预抓高度 269.406。偏移只用一次。场景版本 1→2，读回成功后才预演。开口 76，名义每侧余 8，检测还要求轮廓和工作区留量。
3. **23.790 到达预抓并复查**。24.443 在实际发令出口再次核对观测。接近计划 `5937299…` 对应下游 UUID `42527722…`。26.854 转入侧面检查，28.567 进入 CLOSE，实测 TCP 在 B 为 (119.315, −323.865, 54.406)。从控制器终态和关节正解分别检查是否完成和是否到位。
4. **29.492 仅允许试抬**。实际闭合到 59.985，稳定双侧接触。场景版本 3 仅放开指定接触，4 计入附着。`T_G_O_hold = inverse(T_P_G_close) @ T_P_O` 来自实测闭合 TCP 和最后核验的方块中心，假设物体相对于指垫不滑移。夹持时视觉被手臂遮挡，在线无法精确量出指间滑移。独立轨迹事后测得本轮滑移 0.019 mm。
5. **34.702 确认持物**。`held` 记录实际 TCP 上升 40.000、双侧接触位 3、开口 60.000，已持续保持 1.1 s。正是这组实测条件触发 `HELD` 反馈。继续保持通过后 35.326 才允许搬运。接触插件按 10 ms 汇总，位 0、1 分别代表两指，位 2 表示底板支撑，位 5 记录窗口内的双侧接触中断。后者能检出 OR 汇总掩盖的单步丢失。
6. **54.092 确认脱离**。静态托盘内底高 165 + 10 = 175，目标中心 (−155, −325, 205)，沿 Y 偏离托盘中心 20。`T_P_G_place = T_P_O_goal @ inverse(T_G_O_hold)`，释放前保留 3 mm 高度间隙。张开到 76，接触位 4，场景版本 5，释放估计只用于撤离避障。
7. **67.446 确认落区**。撤离到 home 后的新观测 `8701a640369d-67400000000` 测得 (−154.713, −324.768, 205.401)。按偏航 2° 时最坏半宽 31.1 mm 加 3 mm 余量检查整个投影，高度误差 ≤2 mm。67.734 停止确认后才返回 OK。独立物理评测测得落点偏差 0.729 mm，连续稳定 2.877 s。

## 4. 复现实验

本机 Ubuntu 24.04 / WSL2，Python 3.12、ROS 2 Jazzy、rclpy 7.1.13、tf2_ros 0.36.23、MoveIt core 2.12.4、Gazebo Sim 8.15、ros_gz_bridge 1.0.25、controller_manager 4.50、joint_trajectory_controller 和 parallel_gripper_controller 4.43.1、OpenCV 4.6。使用系统 Python。若依赖装在仓库的 `.ros-deps`，按[开发文档](development.md)加载本地环境。构建和测试独占一个终端，结束后再演示。

```bash
scripts/setup_env.sh
scripts/build.sh
scripts/test.sh
```

### 手动分终端

终端 A、B、C 都从仓库根目录加载下列环境。224 是本次手动演示的专用空闲域。只在本机隔离仿真使用。A 启动前先单独执行两个查询，均无输出再启动。有其他进程则换一对未使用的域与分区。此流程与一键入口互斥。

```bash
source scripts/workspace.sh
load_jazzy
load_setup "$WS/install/setup.bash"
set +u
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=224 GZ_PARTITION=vp15_224 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
```

终端 A 的检查与启动如下。保持运行。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab use_moveit:=true pick_layout:=visual
```

终端 B 负责独立布置、健康检查、同步和启用。`--arrange-only` 只操作这次新建的空世界。确认控制器就绪、底盘停车、未启用、无活动目标，且同步结果没有预置 cube。若任何一步失败，停止本轮。

```bash
/usr/bin/python3 scripts/visual_bench.py middle --arrange-only --domain 224
ros2 interface show embodied_interfaces/action/PickAndPlace
ros2 action info /robot/pick_and_place
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
ros2 run embodied_tools pick status
ros2 run embodied_tools pick sync
ros2 run embodied_tools pick enable
```

终端 C 每个新世界只选一个请求。第一条查看标准反馈。第二条使用仓库客户端在接近时取消，去掉 `--cancel APPROACH` 后可以在运行中按一次 Ctrl+C 请求取消并继续等终态。可选 `PLAN`、`APPROACH`、`TEST_LIFT`、`RETREAT`。持物取消只在已核实的低位桌面上方实验。

```bash
ros2 action send_goal /robot/pick_and_place embodied_interfaces/action/PickAndPlace "{object_id: red_cube, destination_id: right_tray}" --feedback
# 或在另一轮使用
ros2 run embodied_tools visual_pick --cancel APPROACH --report data/runs/task15/cli.json
```

终端 B 可同时查看状态。紧急撤权直接运行最后一条，它会影响当前执行者，业务终态为 ABORTED。正常结束时服务端也会撤权。报告以 UUID 和阶段名保存。若客户端异常退出，先查状态，任务仍活动时撤权，核实停止后再保存报告。

```bash
ros2 run embodied_tools pick status
ros2 run embodied_tools pick report --output data/runs/task15/manual_report
ros2 run embodied_tools pick disable
```

A 按 Ctrl+C，等子进程全部退出，重新查询空域与分区后从 A 重建布局。已持物或停点未知时禁止在原世界通过重新启用、清场、瞬移、回零或松爪继续。


### 自动实验和只读回放

从同一环境只运行一个试验入口。脚本自行检查空域，默认域为 222，按需传 `--domain`。各轮打印并保留 `data/runs/task15/<布局>-<随机编号>`。若机器同时软件渲染多个世界，帧可能过期，请串行运行。失败后先查看证据，重新建世界复验。下列命令按 E1 至 E6 排列，取消和故障用例预期不返回任务成功。

```bash
for layout in left middle right
do
  /usr/bin/python3 scripts/visual_bench.py "$layout" --execute
done
/usr/bin/python3 scripts/visual_bench.py left --move middle --execute
/usr/bin/python3 scripts/visual_bench.py left --move outside --execute
for layout in empty blue pair tray
do
  /usr/bin/python3 scripts/visual_bench.py "$layout" --execute
done
/usr/bin/python3 scripts/visual_bench.py middle --execute --cancel APPROACH --bag
/usr/bin/python3 scripts/visual_bench.py middle --execute --cancel TEST_LIFT
/usr/bin/python3 scripts/visual_bench.py middle --execute --cancel RETREAT
/usr/bin/python3 scripts/visual_bench.py middle --execute --concurrent --revoke
/usr/bin/python3 scripts/visual_bench.py dev --execute --bag
```

换位实验只在 PLAN 的专用 BARRIER 反馈、停车、未发出首条机械臂轨迹时，由独立夹具移除旧模型并生成新的自由动态方块。夹爪此前已空载张开。屏障不含坐标，恢复需匹配 UUID。`--online` 可单独关闭评测进程以排查数据依赖，不能替代完整评测。

- `fixture.json` 记录夹具选项、代码与配置摘要，`scene.json` 是第一次同步的静态布局。
- `events.json` 记录客户端接单、反馈、取消和终态。`online.json` 包含服务端的 stages、timeline、commands 和 samples。`sim` 是仿真秒，`wall` 为本次开机的单调秒，不能跨重启比较。`frames/<observation_id>` 按观测编号保存原始帧和标注图。
- `result.json` 为客户端实际收到的结果。接单前拒绝时只查 `rejection.json` 和日志。`physics.json.gz` 是独立世界流，`physics.json` 是离线评测。中途停止显示 UNCONFIRMED，仅表示未通过整轮放置评测。不能据此推断取消失败。
- `/usr/bin/python3 scripts/visual_report.py 目录1 目录2 > /tmp/visual-results.json` 只读取结束后的目录并核对请求和计划编号。精简记录保留各段目标、实测值、UUID、判定证据和独立评测，完整目录和 bag 留本地。`observations` 为通过的观测窗口数，`plans` 是分段计划数，`attempts` 仅计物理夹取。

只读回放另开空域，无 Gazebo、控制器、Action 服务端或其他节点。使用启用了 `--bag` 的那一轮实际目录替换路径。回放只核对白名单观测、计数与晚加入 TF，不重发目标。取消、指令和接触证据从同目录 JSON 关联。[Task 08](sensors.md) 解释了白名单。

```bash
export ROS_DOMAIN_ID=225 GZ_PARTITION=vp15_225
ros2 node list --no-daemon --spin-time 2
gz topic -l
# 均为空时，每次只播放一份
ros2 run embodied_bringup observation_bag play --rate .5 data/runs/task15/dev-8da9dfdebf/bags/embodied_*
```

### Python 集成

下例在主线程使用已启用的隔离实例。`send` 持有本次 GoalHandle，按回调记录反馈，并在接近运动开始后申请取消。删除 `cancel` 参数即可请求完整抓放。若监听函数很慢，应另行处理耗时工作，避免阻塞客户端 spin。

```python
from embodied_tools.pick import Client
from embodied_tools.visual_client import send

client = Client()
events = []
try:
    result = send(client, cancel="APPROACH", events=events)
    for event in events:
        if event["event"] == "feedback":
            print(event["stage"], event["detail"])
    if not result["accepted"]:
        print("请求被拒绝，查状态与服务端日志")
    elif not result["stop_confirmed"]:
        print("停止未知，保持锁定", result["trace_id"])
    elif result["status"] == 4 and result["success"]:
        print("抓取和放置均已验证")
    elif result["status"] == 5:
        print("已取消", result["grasp_status"], result["placement_status"])
    else:
        print("中止", result["code"], result["failed_stage"])
except TimeoutError as error:
    print("结果未知，禁止重发", error)
finally:
    client.close()
```

`send` 会实时输出反馈 JSON。原生接单前拒绝没有服务端 Result，接单后状态 4、5、6 分别对应 SUCCEEDED、CANCELED、ABORTED。`NOT_CHECKED` 表示尚未进入检查，`UNKNOWN` 表示证据不足，`FAILED` 表示有失败证据，`CONFIRMED` 保留已验证的阶段事实。搬运后丢失信号时须结合 code 和 phase 判断现场，不能仅看曾经确认过的 grasp_status。

## 5. 排障

以下命令在手动演示的 B 终端中运行。`pick report` 后使用输出文件检查字段。不允许因查错而向已锁定的世界再发运动。

| 现象 | 第一条检查命令 | 关键字段与复验 |
|---|---|---|
| 请求被拒绝 | `ros2 run embodied_tools pick status` | 检查 IDLE、contacts、许可和服务端拒绝原因。空域重建后先 sync 再 enable |
| 一直等新帧 | `ros2 topic echo /camera/side_measurement --once` | 看 live、frame_key、stamp_ns 与标定版本，检查 /clock 与同刻 TF，单独运行并核对三帧递增 |
| 识别成功但不能规划 | `ros2 run embodied_tools pick show` | 看 revision、diff、JOINT_LIMIT、碰撞阶段，核对 P 系与侧桌范围，在隔离世界重跑 middle |
| 持续触发重规划 | `ros2 run embodied_tools pick report` | 对比 readback 锚点与 discard，检查支架、坐标和底盘。固定布局应无 discard |
| 抓取偏移两次 | `ros2 run embodied_tools pick report` | 看 TCP 和 center 的 Z 差是否为 14 mm。运行 test_visual.py 的偏移注入 |
| 接近时遮挡 | `ros2 topic echo /camera/side_measurement --once` | 检查 red、face、遮挡图和剩余时间。初见遮挡应拒绝，正常接近可见 face_tracking |
| 试抬掉落 | `ros2 run embodied_tools pick status` | 检查开口、接触位 3、35 和 HOLD_LOST。先停机，低位 TEST_LIFT 取消复验 |
| 松开后未确认 | `ros2 run embodied_tools pick report` | 看 detached、底板支撑、placement 和新时间戳。空托盘重跑，禁止复用旧图 |
| 取消后仍有运动 | `ros2 run embodied_tools pick disable` | 优先撤权，再查 cancel_reply、child、cancel_ack、下游终态和 stop_confirmed。停止未知则隔离保留现场 |
| 复位后仍锁定 | `ros2 run embodied_tools pick status` | 对比 run_id、session、PICK_RESET_REQUIRED。关闭该隔离世界并确认空域后重新建场 |
| 同步失败或反馈过期 | `ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once` | 看 reason、base_stopped、time_consistent，检查录制启动和 CPU 负载，单进程复验，不放宽 TTL |


## 6. 实验结果和证据索引

完整在线报告与独立评测在本机 `data/runs/task15/`。下文以目录名或 UUID 前缀索引[随仓库保留的记录](../data/examples/task15/results.json)。验收状态仅限这组仿真和指定测试。

### E1 · 三个独立起点 PASS

三个世界使用相同指纹 `a1cf2d3…`，配置文件没有 source。下表长度单位 mm，时间单位 s。真实起点来自独立评测，目标和实测 TCP 都换算到 P。原始 `actual_B` 在 B，例如中间起点实测 x = 119.315。视觉误差是三维欧氏距离，开口取 CLOSE 末次实际宽度，离桌高度取 TEST_LIFT。

| UUID 前缀 | 真实起点 P | 视觉误差 | 目标 TCP P | 实测 TCP P | 开口 | 离桌 | 放置偏差 | 稳定 | 在线 / 物理 |
|---|---|---:|---|---|---:|---:|---:|---:|---|
| 9fa6155e | 28, −303, 195 | 0.797 | 27.325, −303.084, 209.415 | 27.325, −303.084, 209.415 | 60.138 | 39.9994 | 0.716 | 2.902 | OK / PASS |
| 3c18644e | 60, −324, 195 | 0.807 | 59.315, −323.865, 209.406 | 59.315, −323.865, 209.406 | 59.985 | 39.9996 | 0.729 | 2.877 | OK / PASS |
| 23a15ba7 | 95, −296, 195 | 0.883 | 94.270, −295.735, 209.418 | 94.270, −295.735, 209.418 | 59.985 | 39.9995 | 0.768 | 2.926 | OK / PASS |

左到右起点变化 (+67, +7)，实测终点变化 (+66.945, +7.349)。每轮 6 个合格观测窗口、9 个分段计划、1 次物理闭合。三轮均通过独立的覆盖、停车、起点、跟随、接触、试抬、搬运、落区和稳定检查。样本仅证明三个测试点，未覆盖整个侧桌。

### E4 · 三次真实取消 PASS

客户端接收 MOVING 后延迟 0.95 墙钟秒请求取消，持物轮则等待 HELD。下表的延迟为服务端接受取消到 terminal 的单调时间差。极差为各关节在取消前 180 ms 和最终 210 ms 仿真时间内的最大位置变化。最后关节值见 `stopped_joints`。三次客户端均收到对应 UUID 的取消确认，父 Action 均为 5，stop_confirmed 均为 true，许可关闭且本次世界锁定。

| 阶段 / UUID | 下游目标和状态 | 停止确认 s | 取消前 / 末段极差 rad | 物体与场景 |
|---|---|---:|---|---|
| APPROACH / 449b4849 | 3fe850b5，确认取消，5 | 1.127 | 0.000682 / 3.69e−10 | 未闭合，60, −324, 195 留桌，world |
| TEST_LIFT / b5eceb5b | 抬升目标已到位 4，无活动子目标 | 0.457 | <1e−16 / <1e−16 | 约 40 mm 低位持物，attached，额外观察 1.405 s，双指接触保持，下降 0 mm |
| RETREAT / dbdf8e48 | a8a65a14，确认取消，5 | 1.094 | 0.020872 / 2.47e−9 | 末点 −154.287, −325.154, 205，接触位 4，world，未做最终视觉复查，放置 UNKNOWN |

这三轮独立整套抓放评测均为 UNCONFIRMED，未计入成功。持物取消不做释放动作，保留关节和载荷现场后关闭隔离世界。


### E2、E3、E5、E6

| 组别 | 判定和可追踪事实 |
|---|---|
| E2 可达换位 PASS | `bcb988b6`，初测 (27.325, −303.084, 195.415)，屏障后改测 (59.315, −323.865, 195.406)。旧 entry `4c2d6fdf…` 记录 discard / TARGET_MOVED，未出现在下游命令。新 entry `d3ba5aec…` 对应子目标 `0fac054e…`，8 个窗口，10 个计划，1 次夹取。物理 PASS，偏差 0.729 mm，稳定 2.868 s |
| E2 移出可用区 PASS | `1b135d4d`，首段 `ae81d79f…` 以 OUTSIDE_WORKSPACE 作废，ABORTED，已确认停止。只有空载张开至 76 mm 的记录，机械臂命令 0 条，夹取 0 次 |
| E3 现场 PASS | `642e2364` 空桌、`255932a2` 蓝块均为 NO_RED，`007fadaf` 两个同色块为 AMBIGUOUS。三次均接单，LOCALIZE 中止，commands 均为空。`bae224ba` 托盘已有方块，接触位 4，保留 IDLE，直接拒绝，没有普通 Result |
| E3 录制帧和隔离注入 PASS | `test_visual.py` 用侧桌 occluded 复现 TOP_OCCLUDED，`test_cube.py` 检查严重遮挡。`test_timed_tf`、`test_unobservable_target`、`test_validity` 覆盖同刻 TF 缺失、过期和历史重放，均在发令前失败。现场也出现过 STALE_FRAME，已发出的动作按停机流程收尾 |
| E5 现场 PASS | `06ce2605` 在 PLAN 期间，第二次抓放、MoveToPreset 和 SetGripperWidth 都被原生拒绝，查询仍为原 UUID 和 ACTIVE。APPROACH 撤权，子目标确认取消，主请求 ABORTED / DISABLED，夹取 0 次，停止确认。`exit_report/6484a919…` 为空桌接单后强制关闭 CLI，服务端继续判断并返回 NO_RED，0 命令。另测未启用及未知类别，均被原生拒绝 |
| E5 隔离注入 PASS | `test_visual_task.py` 覆盖空抓不附着、双指接触丢失、窗口中断位、过期接触、时钟回跳、重启换代、释放后看不到和落区错误。`test_robot_api.py::test_faults` 使用实际 ROS 和隔离下游替身检查迟到接单、取消竞争、断流、暂停和停止未知。未在 Gazebo 强制制造掉落 |
| E6 只读回放 PASS | 成功 `32fb1206`（开发轮 dev-8da9dfdebf，物理 PASS），取消 `449b4849`（middle-4025820506）。11 种白名单话题，RGB、深度、内参各 831 / 343 条。录制器分别报告传输层丢失 1 / 3 条，未宣称无损。以实际写入内容计，两轮 0.5 倍速回放计数、摘要和晚加入 TF 均通过，详见 replay_ok.log、replay_cancel.log |

```bash
ros2 run embodied_bringup observation_bag play --rate .5 data/runs/task15/middle-4025820506/bags/embodied_*
```

### 基线、失败和局限

- 同一 manipulation_lab 的 Task 12 已知位姿入口用 `/usr/bin/python3 scripts/pick_bench.py trial --execute --domain 211` 和 `cancel-approach` 分轮复验。`base_trial` 的 a83285d1 物理 PASS，`base_cancel-approach` 的 c97d6f94 在接近中取消。`base_vision.json` 为 Task 14 冻结帧只读 GEOMETRY_ONLY。新侧桌停机只读 `static` 在仿真 38.667 s 得到 B 系 (99.327, −314.743, 40.405)，无执行。旧腕部工作区与侧桌外参不同。
- 数据入口为 `sensor_msgs/Image`、`CameraInfo`、`tf2_msgs/TFMessage` 和 `/clock`。`/robot/state` 使用 RobotState，`/robot/set_enabled` 使用 SetBool，状态与报告服务使用 ManageScene。`/arm_controller/follow_joint_trajectory` 和 `/gripper_controller/gripper_cmd` 分别使用 FollowJointTrajectory 和 ParallelGripperCommand。接触为 Gazebo 带仿真时间戳的 Int32。受管出口沿用 [Task 12](pick_and_place.md)。
- 最早开发轮 `dev.json` 在 PRE_GRASP 遮挡，`dev2.json` 在 PLAN 超限，过渡高度从 55 改为 25 mm 并增加竖直对齐。`dev5.json` 的 88bb8e85 在未启动独立评测器的情况下在线成功，物理评测 NOT RUN。`63b999ce`、`4b75dca1`、`c0bc080a` 在接近阶段因遮挡中止，后来改用受限的前侧面跟踪，计时起点移至实际发令复查，未放宽几何阈值。
- **曾有一次在线误报**。旧配置 `8f6ad724` 在 43.306 s 有一个物理步仅左指接触。虽已落稳，独立 carry 检查 FAIL。原 10 ms 按位或掩盖了中断。增加中断位，并将水平带载速度从 85 降至 50 mm/s。之后 E1 在原三个起点全部重测。正式 E1 和可达换位均无误报或物理通过而在线未确认的漏报。
- `swap`、`out` 的模型更换触发 GAZEBO_ENTITIES_CHANGED，原因是 Gazebo 还发布了独立的 cube_body_visual。入口同步排除目标 visual 后重跑。`swap2` 在撤离期间会话中断，终态未知。三个旧请求缺少客户端终态，保留为 INCOMPLETE。`middle-eb20ead3cd`、`middle-a170c1a136`、`middle-ce0594fc72` 分别在录包启动时遇到场景失效、BASE_MOVING 和仿真推进超时，未发送 Goal。改为录制就绪后重新确认停车，给布置阶段留出墙钟时间。
- 负载高时旧窗口会超过 250 ms。`fbcc2986` 换到界外后旧计划作废，但因窗口首帧先过期而报告 STALE_FRAME。现在优先核验最新帧，仍需整窗有效才能通过。并发首轮 `305a3356` 和手动 `cli-stale.json`、`cli-stale2.json` 的 9e660d5e、426c692d 在 PRE_GRASP 过期停机，没有进入 CLOSE，均未计为成功或主动取消。

### 统计口径

下表只统计指定验收轮。完成指接单后获得终态，包括中止。拒绝指没有接单，未计入完成数。负例期望的是不进行错误抓取，识别失败可以在接单后返回。E6 的取消复用 E4。并发的三个竞争 Goal 单独统计。

| 组别 | 请求 | 接单 | 完成 | 成功 | 取消 | 未知 | 错误接受 | 误报 / 漏报 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| E1 正常 | 3 | 3 | 3 | 3 | 0 | 0 | 0 | 0 / 0 |
| E2 换位 | 2 | 2 | 2 | 1 | 0 | 0 | 0 | 0 / 0 |
| E3 现场负例 | 4 | 3 | 3 | 0 | 0 | 0 | 0 | 0 / 0 |
| E4 主动取消 | 3 | 3 | 3 | 0 | 3 | 0 | 0 | 0 / 0 |
| E5 撤权及三个竞争者 | 4 | 1 | 1 | 0 | 0 | 0 | 0 | 0 / 0 |
| E6 额外成功轮 | 1 | 1 | 1 | 1 | 0 | 0 | 0 | 0 / 0 |

原型调试、恢复后重测和手动探测另记，未用重复成功覆盖早期失败。E4 的任务取消不属于漏报。另做 `/usr/bin/python3 scripts/visual_bench.py middle --execute --cancel PLAN`，`b0dc6c2e` 在规划中取消，未发下游命令，已确认停止。

### A01 至 A16 验收索引

对应的实验命令在第 4 节。下列测试从项目根目录、加载工作区后执行。测试只读原始 NPZ，软件注入不会连接现场控制器。

```bash
/usr/bin/python3 -m pytest -q ros2_ws/src/embodied_perception/test \
  ros2_ws/src/embodied_bringup/test/test_pick.py \
  ros2_ws/src/embodied_tools/test/test_visual_task.py
(cd ros2_ws && colcon test --packages-select embodied_tools embodied_perception --return-code-on-test-failure)
(cd ros2_ws && colcon test --packages-select embodied_bringup --ctest-args -R '^sensor_scenes$' --return-code-on-test-failure)
(cd ros2_ws && colcon test-result --verbose)
/usr/bin/python3 -m pytest -q -s scripts/test_heartbeat.py
```

| 验收 | 状态 | 命令组与实际证据 |
|---|---|---|
| A01 | PASS | 基线命令、`base_trial`、`base_cancel-approach`、`static`、`base_vision.json`，第 4 节版本 |
| A02 | PASS | 终端 B 的 interface show、action info，`interface`、`action_info`，E1 与 E4 实际反馈和终态 |
| A03 | PASS | `manual.log` 的未启用拒绝、空 ID 单测，E1 三次 goal 只有两个字段 |
| A04 | PASS | `visual_pick.yaml` 无 start，`scene.json` 无预置 cube，`dev5.json` 在线独立运行，E2、历史帧和发布源检查 |
| A05 | PASS | E3 三次定位中止、一次接单前拒绝，缺 TF、遮挡和错误标定为离线测试 |
| A06 | PASS | `test_geometry_and_occlusion`、`test_tray_evidence`，E1 readback、actual_B 和实测托盘偏差 |
| A07 | PASS | E2 两个失效计划均无下游命令，visual_report.py 对 discard 和已发令集合查交集 |
| A08 | PASS | E1 held、lift_mm、tracking、carry，E5 空抓与接触中断注入 |
| A09 | PASS | `3c18644e` 的 face_tracking、阶段版本 1 到 5、附着和脱离，E4 持物轮仍为 attached |
| A10 | PASS | E1 placement 与 settled，E4 撤离取消，E5 不可见和越界注入 |
| A11 | PASS | E1 物理 3/3，同一配置和 Goal |
| A12 | PASS | E4 三轮 control、cancel_ack、before_cancel、after_stop 与独立物体末点 |
| A13 | PASS | E5 `06ce2605` 的 competition、DISABLED 和 stop_confirmed |
| A14 | PASS | E5 故障注入、`test_faults`、`test_stale_contact_and_scene`、`b0dc6c2e` 规划取消，实际异常退出见 exit.log |
| A15 | PASS | E1、E2、E6 和历史 `8f6ad724` 的独立 carry 失败在同一精简记录中 |
| A16 | PASS | 上述命令及 E6、`replay_ok.log`、`replay_cancel.log`，原有测试分段复验见下文 |


| 验证层次 | 状态 | 本机证据（相对 data/runs/task15） |
|---|---|---|
| 依赖和构建 | PASS | `setupfinal.log`，`buildfinal.log` 中 9 包完成 |
| 数学、冻结帧、状态机和注入 | PASS | `unitfinal.log`，68 项，3 条 Protobuf 依赖警告 |
| ROS 集成与旧功能 | PASS（分段） | `regression.log`、`reg3.log`、`regunit.log`、`sensor5.log`、`aggregate5.log` 汇总为 195 项，0 错误、失败或跳过。`heartbeat.log` 跨语言 4 项另过。各层存在重复用例，不相加 |
| Gazebo 物理和独立评测 | PASS | E1、E2、E4、E5 和 E6 的实际记录，调试期 1 次误报另列 |
| 单次连续执行 scripts/test.sh | BLOCKED | 首次在 bringup 时工作会话中断。续跑时传感器测试先后出现 Gazebo 退出超时、创建标靶的服务超时，最终独占资源按原断言复跑两个世界通过 |
| GUI 观察、远端 CI | NOT RUN | 本次为无图形本机验证。关键帧来自实际相机数据 |

最终构建后单独运行本页开头的 middle 演示，`b7c85c17` 在线 OK，独立检查 9 项全过，物理放置偏差 0.729 mm，稳定 2.921 s。该复验不重复计入 E1。已确认机器人停止后，部分轮次退出较慢。`middle-15e7c1fdc9/simulation.log` 显示 robot_api 在 SIGINT 后 17 s 仍未退出，Launch 升级到 SIGTERM 后干净结束。手动串行复验 `f7e378fc` 的 `visual_pick --cancel APPROACH` 收到上下游取消确认，`manual.log`、`cli.json` 和 `manual_report` 的 UUID 一致，查询显示 moving=false。复查域 222、224、225 和对应 Gazebo 分区均为空。退出耗时与执行期间的停止确认分别记录。

Task 16 可沿用 trace_id、阶段、尝试次数、故障码、停止确认、物体归属、独立 checks 和物理误差。需要补做未知载荷的人工交接与恢复、重启后现场重建、可证安全的重试条件以及冻结配置的批量统计。当前只允许每个隔离世界一次正式接单。
