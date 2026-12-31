# EmbodiedBot 传感器、录制与只读回放

[Task 13 腕部相机几何](camera_geometry.md)复用 RGB、深度、CameraInfo 和观测白名单，提供按采集时间冻结与查询三维表面点的入口。

在同一台四轮机器人上，先看见桌面，再按像素量距离，最后把一次操作带离仿真重看。所有数值来自本项目的无噪声仿真基线，未做真机标定。只在独立的本机 ROS 域与 Gazebo 分区运行，不连接硬件。

本文数据使用默认底盘相机。可选的 [机械臂实验](arm_kinematics.md) 通过 `arm_lab:=true` 把唯一的仿真 RGB-D 视角移到腕部，话题不变，光学帧改为 `wrist_optical_frame`。

## 启动与退出

从仓库根目录开始。终端 A 用系统 Python 和 Jazzy 安装环境，依赖检查缺包时按[开发指南](development.md)处理。测试会启动隔离实例，等它退出再做手动实验。

```bash
scripts/check_env.sh
scripts/setup_env.sh
# 需要安装缺失依赖且有权限时才执行 scripts/setup_env.sh --install
scripts/build.sh
scripts/test.sh
```

A、B、C 每个终端都先执行下面一段。97 是示例域号，已被占用时所有终端一起换。`ros2 node list` 应在首次启动前确认域中没有其他机器人。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
ros2 node list --no-daemon --spin-time 3
```

A 启动整机，下列命令每次只运行一条。B 做检查或按实验操作，C 可并行录制。切换场景时先确认停车、结束客户端和录制，再在 A 按 Ctrl+C，等所有进程结束。重启前复查域内节点。

```bash
ros2 launch embodied_bringup bringup.launch.py world:=indoor_room use_rviz:=true
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab gui:=true use_rviz:=true
ros2 launch embodied_bringup bringup.launch.py world:=empty_world use_rviz:=true
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab use_control:=false resolution:=320x240
ros2 launch embodied_bringup bringup.launch.py use_sensors:=false
```

默认 `mode:=sim world:=empty_world use_control:=true use_sensors:=true resolution:=640x480 paused:=false gui:=false headless_rendering:=true use_rviz:=false`。`gui` 只控制 Gazebo 窗口，图像和 GPU 激光仍需服务端 OGRE2 渲染。受控 RViz 固定系为 `odom`，被动模式只看机器人内部树。原 `embodied_simulation simulation.launch.py` 保持传感器默认关闭。等待 `sensors ready` 后再查状态，空场应见控制器就绪、应用 `DISABLED`。室内和实验室保持运动限制。

![室内临时红色平面靶、相机、深度、激光和四轮机器人在 RViz 中的实测画面](sensor_view.png)

图中红靶仅用于测距测试，正常启动看见的是原场景。**启动只让机器人准备好接收请求，运动要另外发起。**

## 从设备查到订阅端

假设 RViz 图像空白，先分清 Gazebo 是否产生了帧、桥是否转发、接收端能否订阅。下面是实时数据流，箭头表示消息去向。

```mermaid
flowchart LR
  S[Gazebo RGB-D / 单层激光 / IMU] --> G[Gazebo Transport]
  G --> B[ros_gz_bridge 单向桥]
  B --> T[ROS 2 观测 Topic]
  C[关节与底盘控制器] --> T
  R[robot_state_publisher] --> T
  T --> M[sensor_monitor 和状态监控]
  T --> V[RViz2]
  T --> W[rosbag2 recorder]
  W --> D[(MCAP)]
  D --> P[独立域 rosbag2 player]
  P --> O[只读订阅校验 / RViz2 / sensor_monitor]
```

B 先看源，再看端点，最后读取一个样本。`--no-arr` 避免打印整幅图。若仿真未就绪，用 Ctrl+C 退出等待。

```bash
gz topic -l
gz topic -i -t /bot/rgbd/image
ros2 topic info /scan -v --no-daemon --spin-time 4
ros2 topic info /camera/image_raw -v --no-daemon --spin-time 4
ros2 topic echo /camera/image_raw --once --no-arr
ros2 topic echo /camera/depth/image_raw --once --no-arr
ros2 topic echo /camera/camera_info --once
ros2 topic echo /scan --once --no-arr
ros2 topic echo /imu/data --once
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
ros2 topic echo /robot/state --once
ros2 topic echo /embodiedos/monitoring/sensors --once
```

表中 Hz 为默认受控空场长测，每仿真秒收到的样本数。前五路的源类型为 `gz.msgs.*`，ROS 类型省略 `sensor_msgs/msg/`。`frame_id` 指明数值在哪组坐标轴上表达，`header.stamp` 是采样时刻。前五路保留 Gazebo 仿真时间，后两路使用控制器的仿真时间。

| Gazebo 源或发布者 | ROS Topic | 源类型 → ROS 类型 | 帧 | Hz | 发布 QoS | 有效性依据 |
|---|---|---|---|---:|---|---|
| /bot/rgbd/image | /camera/image_raw | Image → Image | camera_optical_frame | 15.000 | R/V/5 | 875 帧同时有深度 |
| /bot/rgbd/depth_image | /camera/depth/image_raw | Image → Image | camera_optical_frame | 14.999 | R/V/5 | 录制平均有效像素 47.615% |
| /bot/rgbd/camera_info | /camera/camera_info | CameraInfo → CameraInfo | camera_optical_frame | 15.000 | B/V/5 | 875 组三路同戳 |
| /bot/scan | /scan | LaserScan → LaserScan | lidar_link | 10.000 | B/V/5 | 录制平均命中 10.526% |
| /bot/imu | /imu/data | IMU → Imu | imu_link | 49.994 | B/V/5 | 静止与正反转实测 |
| joint_state_broadcaster | /joint_states | JointState | base_link | 100.000 | R/T | 按关节名核对反馈 |
| base_controller | /odom | nav_msgs/msg/Odometry | odom → base_footprint | 50.000 | R/T | 对照世界运动 |

QoS 是发布端能提供和订阅端要求的送达方式。R 为可靠，B 为尽力，V 为仅实时，T 为保留最后历史供晚加入者读取。5 是配置的队列深度，本机 DDS 在 `topic info -v` 中部分深度显示 UNKNOWN。大图曾用尽力投递，只收到约 12.2～12.7 Hz，改用可靠小队列后达到约 15 Hz。监控和 RViz 订图深度 5，扫描用尽力。录制端图像与短消息深度 10，后者尽力，静态 TF 和描述使用 R/T。见[桥表](../ros2_ws/src/embodied_simulation/config/sensors.yaml)、[录制配置](../ros2_ws/src/embodied_bringup/config/bag_qos.yaml)与[回放配置](../ros2_ws/src/embodied_bringup/config/play_qos.yaml)。

被动模式由 `/model/embodied_bot/joint_state` 经关节桥单独提供关节，无里程计。实时 `/clock` 只来自时钟桥。TF 是随时间查询的坐标系关系，机器人内部固定边由 robot_state_publisher 发到 `/tf_static`，活动关节和底盘分别负责 `/tf` 中不同的边。Gazebo `/world/empty_world/pose/info` 只用于独立比对。**看见话题名后，还要确认同一时刻的数据、坐标和订阅条件都对得上。**

## 实验一 · 在 manipulation_lab 量桌板

让 A 以 640×480 启动实验室。像素 `(u,v)` 是图上一格，从左上角向右、向下编号。光学帧向右为 +X、向下为 +Y、向前为 +Z。下面的 Z 指光轴方向深度，斜距还包括横向偏移。雷达和 IMU 采用车体轴。

```text
相机侧视                         车体俯视
            • 像素对应的物点               +X 前，0°
          / |                            ↑
   斜距  /  |                      +Y 左 ← ⊙ IMU +Z 朝上
       /    |                    +90°     ↺ 左转角速度为正
镜头 O ─────┴─→ 光轴 +Z                  右方 −90°
       ← Z →
```

B 读一幅原始深度，用行步长定位像素。画面上方棕色区域是桌板底面，前向镜头低于桌面，不能指望从这里看到桌上物体。RViz 把 0.05～4 m 映射到显示亮度，屏幕颜色不能直接换算为原始米数。

```bash
/usr/bin/python3 - <<'PY'
import rclpy
from sensor_msgs.msg import Image
from embodied_tools.sensor_checks import depth_view, depth_stats
from rclpy.wait_for_message import wait_for_message
rclpy.init()
node = rclpy.create_node("read_pixel")
ok, msg = wait_for_message(Image, node, "/camera/depth/image_raw", time_to_wait=8)
if ok and msg.encoding == "32FC1":
    z = depth_view(msg)
    print(msg.header, z[50, 320], z[430, 320], depth_stats(z))
else:
    print("请检查深度发布者和编码")
node.destroy_node()
rclpy.shutdown()
PY
```

- 实测 `rgb8` 与 `32FC1` 同为小端，行步长 1920、2560 字节，长度 921600、1228800。`32FC1` 以米计，`16UC1` 以毫米计，后者的零表示无效。几何裁剪 0.05～8 m。录制首帧有效 47.699%，+∞ 160670 个，零、NaN、−∞ 和其他有限越界均为 0。远处没有命中可以是 +∞，不能按零米处理。在线只抽约 4800 点，离线可统计全图。
- 焦距 `fx=fy=554.256` 像素，来自 `640/(2 tan 30°)`。主点 `(cx,cy)=(320,240)` 是光轴落点。K 的行是 `[fx,0,cx] [0,fy,cy] [0,0,1]`，P 在 K 右侧加一列零，畸变模型 `plumb_bob`，五个系数为零。相机固定关节合并后相对车底在 `(0.280,0,0.121) m`，比壳体安装原点前移 15 mm。桌底高 0.270 m，像素 (320,50) 的预测 Z 为 `(0.270−0.121)×554.256/(240−50)≈0.435 m`，实测 0.435803 m，RGB 为 (81,61,42)。下方 (320,430) 地面为 0.352045 m。斜距为 `Z × √(1+((u−cx)/fx)²+((v−cy)/fy)²)`。
- 进一步用[室内测试](../ros2_ws/src/embodied_bringup/test/test_scenes.py)在源世界的临时实例里放置两个宽 0.5、高 0.44、厚 0.1 m 的红靶，中心 y=0.1 m。检查实际机器人世界位置和姿态后，正对平面预期 `Z=靶中心 x−0.05−车底 x−0.280`。无噪声、正对、中央远离边缘，事先要求中央 11×11 有效比例超过 95%、误差小于 3 cm，边缘投影误差不超过 3 像素，给离散光栅和车体微小倾角留余量。

| 靶中心 x (m) | 预期 Z (m) | 中位 Z (m) | 绝对误差 (m) | 有效 | 左上边缘预测 → RGB、深度实测 |
|---:|---:|---:|---:|---:|---|
| 2.0 | 1.66999967 | 1.6699998 | 1.72×10⁻⁷ | 100% | (203.84,134.13) → (204,134) |
| 1.2 | 0.86999967 | 0.86999977 | 1.01×10⁻⁷ | 100% | (97.02,36.77) → (97,37) |

单个 RGB-D 源有相同光心、分辨率、投影与边缘，两路消费端都订 `/camera/camera_info`。录制中 15 Hz 的两路按同一源戳一一精确匹配，窗口 0 ms，分母取两路较大帧数。875/875 配对，三路同戳也为 875 组，双方未匹配均为 0，时间差中位数和 P95 均为 0 ms。实时检查只在滑动窗口共同时间段内计算。**同一像素量同一处时，先对齐光心、投影和采样时间。**

## 实验二 · 在 indoor_room 分辨左右墙

A 切换到室内。激光原点位于车底坐标 `(0.162,0,0.195) m`，单层扫描只会击中穿过 19.5 cm 高度的几何体。B 读取指定角度，数组从 −π 到 +π，包含两个端点，共 361 束，步长 1°。强度实测 361 项，也允许为空。量程为 0.06～8 m。

```bash
/usr/bin/python3 - <<'PY'
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
rclpy.init()
node = rclpy.create_node("read_rays")
ok, scan = wait_for_message(LaserScan, node, "/scan", qos_profile=qos_profile_sensor_data, time_to_wait=8)
if ok:
    print(scan.header, {a: scan.ranges[180+a] for a in (-180, -45, 0, 90)})
else:
    print("请检查激光发布者")
node.destroy_node()
rclpy.shutdown()
PY
```

| 射线与最近表面 | 预期 m | 实测 m | 绝对误差 mm |
|---|---:|---:|---:|
| +90° 左侧北墙内面 | 2.450 | 2.450150 | 0.15 |
| −45° 右前箱体西面 | (1.15−0.162)√2 ≈ 1.397243 | 1.402776 | 5.53 |
| 0° 远靶前表面 | 1.788 | 1.788109 | 0.11 |
| 0° 近靶前表面 | 0.988 | 0.988060 | 0.06 |

原场景 0° 对着开口，为 +∞。后方约 0.149 m 会扫到机械臂，侧墙和箱体方向无遮挡。室内样本有效深度 80.312%、激光命中 93.629%，空场则低得多。**从雷达原点沿指定方向找第一处相交的表面，桌腿和桌面可能给出完全不同的答案。**

## 实验三 · 在 empty_world 录下转弯、停车、伸臂与回收

A 启动受控空场。B 检查 `/robot/get_status`，确认空闲、控制器就绪、底盘已停且许可关闭。演示仅限这个隔离世界。其他键盘、运动客户端和控制发布者都要退出。若同时运行 RViz 和软件渲染，B 可在录制前按本次实测降低目标实时系数，确认返回 true。实时系数是经过的仿真秒数除以现实秒数，0.5 让机器有约两倍处理时间。

```bash
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
gz service -s /world/empty_world/set_physics --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 4000 --req 'real_time_factor: 0.5, max_step_size: 0.001'
```

C 用独立目录限时录制，等日志确认所有订阅建立，再保留一段静止数据。默认分辨率原始图像 `(1920+2560)×480×15=32.256 MB/s`，30 仿真秒约 0.968 GB。工具按每墙钟秒 40 MB 加 1 GB 余量检查空间，175 秒需 8 GB，最长 300 秒。写入期间轮询文件大小，到 40 MB × 设定秒数时正常收尾，缓存刷盘可能超出少量。MCAP 用 `zstd_fast`，场景复杂时不要照搬示例压缩比。

```bash
df -h .
ros2 run embodied_bringup observation_bag record data/bags --seconds 175
```

B 逐条执行，上一条成功且确认停止后才继续。`control_demo` 是旧仿真调试入口，需与受管预设互斥。底盘演示自行完成前进、后退、左右转及停车。等程序退出、`base_stopped=true`、无活动目标后才启用预设。每次预设核对 `success=True` 和 `stop_confirmed=True`。收回后撤销许可，确认禁用才运行夹爪。可在另一终端按前面的单路命令同步读数。

```bash
ros2 run embodied_control control_demo --ros-args -p scenario:=base
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools preset_client ready
ros2 run embodied_tools preset_client stowed
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
ros2 run embodied_control control_demo --ros-args -p scenario:=gripper
```

遇到 `DATA_STALE`、`BASE_MOVING`、拒绝或失败就停下，查状态和[许可规则](robot_interfaces.md)，待反馈恢复并再次确认停车、空闲与许可。首次并行高负载录制时因数据过期停止，第二次按上面的 0.5 录制，回收前也曾被拒。复查停止状态、重新取得许可后才完成回收。夹爪恢复并静止后，C 按 Ctrl+C 或等限时结束，等 `Recording stopped`、索引和计数输出，再退出 A。无需修改任何控制门限。

实测车体前进 0.450005 m、后退 0.450155 m。四轮滑移时，世界偏航增量左 +0.744208 rad、右 −0.748371 rad，轮式里程计分别为 +1.20040、−1.20747 rad。里程计积分的是轮转动，侧滑让它高估车身转角。第二臂关节从 −0.55 到 0.32 再回 −0.55 rad。双指间距约 60→30→0→60 mm。

IMU 与底盘轴向一致，姿态四元数表达相对仿真世界参考的姿态。世界重力朝 −Z，静止时传感器测到支撑造成的 +Z 比力。100 个静止样本的角速度均值约 `[−1.85e−18,−6.19e−17,1.19e−18]`、标准差 `[9.08e−18,3.67e−16,2.74e−18]` rad/s，加速度均值约 `[−2.78e−8,1.43e−17,9.81]` m/s²。协方差全零表示未知，首项 −1 表示该项不可用。左、右转中取绝对角速度超过 0.2 的样本，Z 均值为 +0.2448、−0.24438 rad/s。**轮子告诉你它转了多少，IMU 和世界姿态能帮你判断车身实际转了多少。**

## 实验四 · 单路故障和独立回放

先退出手动仿真。以下测试在独立域启动真实场景，另起一个监控实例，只向测试话题转发扫描和深度，不向生产话题注入假消息。室内测试还会录制临时短包，退出原仿真后独立回放。被动实验室负责暂停与整场 reset。受控整场 reset 仍沿用[重启流程](simulation.md)。

```bash
/usr/bin/python3 -m pytest -q ros2_ws/src/embodied_tools/test/test_sensors.py
(
  cd ros2_ws
  PYTEST_ADDOPTS=-s colcon test --packages-select embodied_bringup --return-code-on-test-failure --event-handlers console_direct+
  colcon test-result --verbose
)
```

查看 `/embodiedos/monitoring/sensors`。每 0.5 墙钟秒报告一次。`received_wall` 跟踪包是否到达，`valid_wall` 只在有效新样本到达时刷新，`stamp` 是源时间。时钟正常时按采样时刻查到 `base_footprint`，历史查询失败不改用最新 TF。

| 状态 | 看什么 |
|---|---|
| OK | 连续至少 3 个有效新样本。合法全无回波可为 no_echo |
| WARN | 前 10 墙钟秒 waiting、warming_up、配对不足或 low_rate。窗口保留约 5 仿真秒的目标条数，满一秒目标条数后检查 90% 下限，给调度抖动留余量 |
| ERROR | 帧错、TF 缺失、重复、倒退、布局错误或无效深度等，不刷新最后有效时间 |
| STALE | 等待超时、单路断流或有效样本过旧，默认 1 秒。时钟缺失、为零或停滞时优先报告时钟原因 |

本机断流时激光单路过期，IMU 仍更新。错误帧名、重复旧戳、无效深度分别触发 ERROR，恢复后检查 `streak≥3` 和 `recoveries` 增加。暂停时墙钟诊断仍工作，回退清掉原时间窗口和 TF 缓存再预热。传感器关闭时不启动相应检查。实时汇总将结果附到 `/diagnostics`，与 Task 07 使用的 `embodiedos/system` 分开，不会因相机故障撤销独立预设，也不放松原有停车和许可检查。

### 在新域重看一次完整操作

先退出旧仿真、桥、控制器、客户端和旧观察者。A、B 都从根目录执行以下命令。145 也须为空闲域。示例路径仅在本机保留，自己的录制换成 C 输出的目录。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=145 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="embodied_${UID}_${ROS_DOMAIN_ID}"
bag=data/bags/embodied_20261226_164003_760381
ros2 bag info "$bag"
ros2 node list --no-daemon --spin-time 3
```

A 只开观察者，等待 RViz 和监控出现。此时 `clock_missing` 符合预期。低分辨率录制需加 `resolution:=320x240`。

```bash
ros2 launch embodied_bringup bringup.launch.py mode:=replay use_rviz:=true
```

B 启动播放器和独立订阅校验。期间可在同域 C 用 `ros2 topic info /clock -v`、`ros2 node list` 和 `ros2 topic list` 检查。结束等 B 打印 PASS，再在 A 按 Ctrl+C。

```bash
ros2 run embodied_bringup observation_bag play "$bag" --rate 0.5
```

- 录制使用 `--use-sim-time`。本机 MCAP 从 110.089 到 168.448 仿真秒，时长 58.359 秒，31.9 MiB。bag 时间是记录时的仿真钟，传感器自身有采样戳，首个时钟内容为 110.088 秒。日历显示 1970 年是仿真时间起点所致。
- 只允许下表中的 11 个名称与对应类型。播放使用已录 `/clock`，不开合成时钟。描述和静态 TF 保留晚加入能力，直接重播动态 TF，不启动第二个机器人状态发布器。不会播放速度、目标、服务或 Action。无控制器、机器人 API 和 Gazebo，不录历史健康与 `/robot/state`，只重算传感器诊断。
- 实测录制器晚加入仍取得一条包含 9 个变换的静态 TF 消息，动静两类合计 22 条不同的边。播放器将白名单按可靠 QoS 发出，先建立校验订阅，再播。初次接收少 2 条 IMU、3 条扫描，调整回放 QoS 和接收核对后以 0.5 倍速重测。下表给出文件和独立订阅回调的结果，未额外测量中间件内部发包数。

| Topic | 文件条数 | 离线收到 |
|---|---:|---:|
| /clock | 58362 | 58362 |
| /tf | 4034 | 4034 |
| /tf_static | 1 | 1 |
| /robot_description | 1 | 1 |
| /joint_states | 5821 | 5821 |
| /odom | 2918 | 2918 |
| /camera/image_raw | 875 | 875 |
| /camera/depth/image_raw | 875 | 875 |
| /camera/camera_info | 875 | 875 |
| /scan | 584 | 584 |
| /imu/data | 2916 | 2916 |
| 合计 | 77262 | 77262 |

核对七路带头消息的源戳、坐标帧和关键内容，包括图像与扫描 CRC32、内参、关节位置、里程计速度、IMU 角速度与加速度。中途加入的监听器用倒数第三次扫描的采样戳查询 `odom → camera_optical_frame` 成功。111.10 秒静止时前轮为零，126.02 秒左转前轮约 −1.12/+1.12 rad/s、IMU +0.302423 rad/s，邻近 126.01 秒里程计 +0.402 rad/s。127.30 秒右转 IMU −0.30195 rad/s，167.44 秒轮速为零、IMU 约 −1.63×10⁻¹⁸ rad/s。

![独立回放，转弯时的传感器 TF 轴与红色里程计轨迹](sensor_replay.png)

录制器报告传输层丢失 4 条，无法逐源确定准确丢包率。**回放核对的是已经写进文件的内容，不能补回录制前丢失的样本。**

## 长测与实际负载

在空场比较三个工况。A 先运行下方第一条。B 单独执行第二条，不录图像、不运动。需要 RSS 时，B 用 `ps -eo pid,pgid,args` 找到本次 Launch 的独立进程组号，在采样命令末尾追加 `--group 数字`，勿选其他进程组。退出 A 后再做关闭传感器的对照。

```bash
# A
ros2 launch embodied_bringup bringup.launch.py world:=empty_world
# B
/usr/bin/python3 scripts/sensor_soak.py --seconds 1800
# 换一轮 A
ros2 launch embodied_bringup bringup.launch.py use_sensors:=false
# 对照 B
/usr/bin/python3 scripts/sensor_soak.py --no-sensors --seconds 40
```

等到 `DISABLED` 且各路至少 10 条才开始连续计时，就绪上限 90 墙钟秒。首轮 10 秒后每分钟打印累计的样本数、源戳跨度、Hz、最大间隔、重复、回退。Hz 用 `(样本数−1)/源戳跨度`，吞吐用墙钟，例如长测 RGB 实际每墙钟秒约 14.84 帧。以下跨度、间隔均用仿真秒。

| 默认 640×480，传感器开 | 样本 | 跨度 s | Hz | 最大间隔 s | 重复 / 回退 |
|---|---:|---:|---:|---:|---|
| RGB | 26711 | 1780.666 | 15.000 | 0.067 | 0 / 0 |
| 深度 | 26710 | 1780.666 | 14.999 | 0.133 | 0 / 0 |
| 内参 | 26711 | 1780.666 | 15.000 | 0.067 | 0 / 0 |
| 激光 | 17807 | 1780.600 | 10.000 | 0.100 | 0 / 0 |
| IMU | 89028 | 1780.740 | 49.994 | 0.040 | 0 / 0 |
| 关节 | 178075 | 1780.741 | 100.000 | 0.015 | 0 / 0 |
| 里程计 | 89037 | 1780.720 | 50.000 | 0.025 | 0 / 0 |

- **开启且无 GUI**。连续 1800.006 墙钟秒，仿真 1780.741 秒，实时系数 0.9893。15706 条应用状态全部控制器就绪、许可关闭，未观察到异常退出。采样进程组保持 10 个进程，首末总 RSS 1169.0→1169.7 MiB。共享页可重复计入，只看趋势。
- **关闭传感器**。40.006 墙钟秒，仿真 39.110 秒，实时系数 0.9776。关节 3912 条、100 Hz、最大 14 ms，里程计 1956 条、50 Hz、最大 30 ms。均无重复或倒退。
- **开启、RViz 和录制**。并发负载下目标显式调为 0.5，订阅完成到停止约 123.285 墙钟秒，记录 58.359 仿真秒，约 0.473。彩色、深度、内参各 15.000 Hz，最大间隔 67 ms。激光 10 Hz、100 ms，IMU 49.966 Hz、40 ms，关节 99.745 Hz、里程计 50 Hz，后两者最长均 140 ms。七路未见重复或倒退。各轮时长、目标和负载不同，不能用差值直接估算渲染开销。
- **场景与图形**。无窗口测试中，受控室内 640×480 约 10 仿真秒收到 151 组同戳 RGB-D 和内参，扫描 10 Hz、IMU 50 Hz。被动实验室 320×240 同样约 10 秒收到 151 组，深度有效 70.417%、激光命中 22.438%，两路原图总负载降至 8.064 MB/s。另在 WSLg 实开 640×480 实验室 Gazebo GUI 和 RViz，室内、空场运动和独立回放也观察了 RViz。缩小分辨率不改变 60° 水平视角。

**仿真中的采样频率和电脑实际处理速度是两件事，平均值还要配合最大间隔一起看。**

## 排障与复验

遇到空画面先判断源、连接、时间和坐标中哪一项异常。下表命令在同域 B 运行，等待无响应时用 Ctrl+C 退出。

| 现象 | 第一条检查命令 | 关键字段 | 可能原因 | 如何复验 |
|---|---|---|---|---|
| RGB 黑屏 | `gz topic -i -t /bot/rgbd/image` | 发布者、Image | 未加载渲染系统、相机被挡 | 换室内，检查 RViz 两图和源戳 |
| 有话题没数据 | `ros2 topic info /scan -v` | Publisher count、Reliability | 域错、订阅要求过高、暂停 | 对齐域和尽力 QoS，echo 一次 |
| 深度全无效 | `ros2 topic echo /embodiedos/monitoring/sensors --once` | valid、nan、pos_inf、step | 远面、编码或行跨度错误 | 改看实验室桌底，按实验一读值 |
| 雷达左右反 | `ros2 topic echo /scan --once --no-arr` | frame_id、angle_min、increment | 数组首项误当正前 | 再对照 +90° 北墙 |
| IMU 方向异常 | `ros2 topic echo /imu/data --once` | 帧、angular_velocity.z、linear_acceleration.z | 安装旋转或误减重力 | 静止查 +9.81，左转查正号 |
| TF 时间不匹配 | `ros2 topic echo /clock --once` | 与 header.stamp 的差 | 墙钟消费者或旧缓存 | 启用 use_sim_time，按源戳重查 |
| 晚加入缺静态 TF | `ros2 topic info /tf_static -v` | Durability、发布者 | 录制或播放未保留历史 | 用随包 QoS 录制，回放查中途加入结果 |
| 双时钟 | `ros2 topic info /clock -v` | Publisher count | 旧桥未退或合成时钟并存 | 清理本次实例，另开隔离域确认唯一源 |
| 回放无图像 | `ros2 bag info "$bag"` | 类型、条数、时长 | 没录到图、订阅太晚或负载高 | 先启动观察者，降低 --rate 后核对数量 |
| WSLg 渲染失败 | `ls -l /dev/dxg /dev/dri` | 设备、DISPLAY、OGRE 日志 | 无窗口会话或 EGL 初始化失败 | 先试 `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch embodied_bringup bringup.launch.py resolution:=320x240`，再单开窗口 |
| 长时间处于 waiting | `ros2 topic echo /embodiedos/monitoring/sensors --once` | clock、count、stamp、streak | 开了暂停、传感器关闭或桥未起 | 对照 Launch 参数，恢复后等 3 条有效新样本 |

本机为 Ubuntu 24.04.4 WSL2、系统 Python 3.12.3、ROS 2 Jazzy（rclcpp 28.1.23、rclpy 7.1.13）、Gazebo Harmonic Sim 8.15.0、ros_gz_sim 和 ros_gz_bridge 1.0.25、RViz2 14.1.24、rosbag2 与 MCAP 0.26.11、gz_ros2_control 1.2.20、ros2_control 4.50.0、ros2_controllers 4.43.1。WSLg 有 `/dev/dxg`，无 `/dev/dri`，服务端实测 OGRE2 + EGL 使用 llvmpipe（LLVM 20.1.2）。不需要更改全局驱动。SDF 转换提示扩展字段 `gz_frame_id`，已检查展开值和实际 ROS 帧。DART 物理 mimic 的既有限制见[仿真说明](simulation.md)。

**先让一条真实消息带着正确时间和坐标到达，再检查画面。**

## 本地验收边界

如果要判断本机是否可以重现实验，从 `scripts/setup_env.sh`、`scripts/build.sh`、`scripts/test.sh` 开始，再按实验四单独检查场景。下面区分原有回归、隔离构建和图形验证。

- 修改前在独立目录通过 6 包、96 项及 4 项跨语言心跳测试。加入整机入口后，在不含旧 build、install、log 的目录复用系统和项目本地依赖，重新解析、构建 7 包并通过 102 项及 4 项心跳。随后加入固定关节合并检查，更新回放时刻查询及视图，单独复测了安装后的 SDF、两种整机场景与小包回放。
- [消息单测](../ros2_ws/src/embodied_tools/test/test_sensors.py)覆盖端序、填充、无效值、协方差、旧戳、时间回退和恢复。[场景测试](../ros2_ws/src/embodied_bringup/test/test_scenes.py)在安装目录外启动，要求真实反馈且退出后没有残留。手动 GUI、完整运动包和长测独立于 CI。现有 GitHub Actions 已配置软件渲染和本地同一测试脚本，未运行远端 CI。
- 并行执行两个工作区的集成测试和额外 RViz 回放时，当前工作区有一次室内 Gazebo 超时退出，Launch 升级到 SIGKILL。CTest 与 pytest 各记录了一次同一失败。该轮临时录制报告 261 条传输丢失，未作为交付示例。原样单独复测 embodied_bringup，两种场景均正常退出，当前工作区汇总 103 项，零失败、零跳过，另有 4 项跨语言测试通过。早期实验室 RViz 退出也曾升级信号，后续回放观察者正常退出。高负载时建议串行运行，真机、原生 Ubuntu 图形栈和持续并行压力都不在这次实测范围内。

**本地结果仅覆盖列出的环境和工况。**
