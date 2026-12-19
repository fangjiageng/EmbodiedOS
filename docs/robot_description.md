# EmbodiedBot V0.1 建模与调试

EmbodiedBot 是通用移动操作机器人的参考模型。当前可以在 RViz2 中独立旋转四轮、摆动六轴机械臂、观察双指同步开合。尺寸和质量是设计估计，未经硬件测量。唯一模型入口为 [embodied_bot.urdf.xacro](../ros2_ws/src/embodied_description/urdf/embodied_bot.urdf.xacro)。

![WSL2 独立 X11 会话中的 RViz2 四轮模型实测画面](embodied_bot_rviz.png)

## 先看装配关系

本次将两轮差速和后部被动支撑球改为四轮独立驱动的滑移转向结构。前后两排轮子为机械臂伸展提供矩形支撑区域，也便于以后逐轮读回转角。代价是转向时要考虑侧滑。箱体加长、加宽并降低甲板，机械臂底座和雷达随甲板下移，RGB-D 模组随前壁前移。机械臂内部运动链、双指联动及传感器轴向保持不变。

机器人主体采用右手系，X 向前，Y 向左，Z 向上。下表中的位置均相对地面参考系 `base_footprint`，尺寸和位置单位为 m，质量为 kg。

| 组件 | 几何与安装位置 | 质量 |
| --- | --- | ---: |
| `base_link` | 0.50 × 0.36 × 0.12，中心 (0, 0, 0.095)，底面离地 0.035 | 10.00 |
| 左前、右前轮 | 半径 0.075，宽 0.045，中心 (+0.18, ±0.21, 0.075) | 各 0.50 |
| 左后、右后轮 | 半径 0.075，宽 0.045，中心 (−0.18, ±0.21, 0.075) | 各 0.50 |
| `arm_base_link` | 圆柱半径 0.073，高 0.05，安装面中心 (−0.06, 0, 0.155) | 0.65 |
| `arm_link_1` | 肩座，圆柱半径 0.050，高 0.100 | 0.65 |
| `arm_link_2` | 上臂，0.055 × 0.055 × 0.200 | 0.95 |
| `arm_link_3` | 前臂，0.150 × 0.050 × 0.050 | 0.75 |
| `arm_link_4` | 腕滚转段，半径 0.032，长 0.075 | 0.38 |
| `arm_link_5` | 腕俯仰段，半径 0.025，长 0.050 | 0.27 |
| `arm_link_6` | 末端法兰，半径 0.027，长 0.035 | 0.20 |
| `gripper_link` | 掌体，0.040 × 0.110 × 0.045 | 0.28 |
| 左、右手指 | 0.075 × 0.012 × 0.026 | 各 0.06 |
| `camera_link` | 0.030 × 0.116 × 0.040，中心 (0.265, 0, 0.121) | 0.14 |
| `lidar_link` | 半径 0.047，高 0.080，中心 (0.162, 0, 0.195) | 0.24 |
| `imu_link` | 仅标记安装位置 (0, 0, 0.095)，方向与底盘相同 | 已计入箱体 |

底盘含四轮共 12.00 kg，机械臂含基座 3.85 kg，夹爪 0.40 kg，相机和雷达 0.38 kg，总计 **16.63 kg**。轮毂、轴盖和镜头等外观细节的质量归入各自主体。模型共有 22 个 Link，其中 17 个实体、5 个纯坐标系。

### 四轮位置与正转约定

`base_footprint` 在水平地面上，`base_link` 位于箱体中心，高度为离地间隙加半个箱高，即 0.095 m。轮心相对 `base_link` 的 Z 为 `0.075 − 0.095 = −0.020 m`，轮底都落在地面。`wheelbase` 是沿 X 的前后轴距 0.36 m，`wheel_separation` 是沿 Y 的左右轮距 0.42 m。前后轮胎间距为 `0.36 − 2 × 0.075 = 0.21 m`，单侧轮胎与箱体间隙为 `(0.42 − 0.045 − 0.36) / 2 = 0.0075 m`。

[base.xacro](../ros2_ws/src/embodied_description/urdf/base.xacro) 中四轮关节轴均为 +Y。圆柱默认轴为 Z，外观、碰撞体和惯性系同时绕 X 旋转 −π/2，关节系保持原方向。正转时轮底相对轮心的速度为 `(0, ω, 0) × (0, 0, −r) = (−ωr, 0, 0)`，纯滚动时车体向 +X 前进。轮毂上的凸起标记仅用于观察转角。

### ros2_control 关节契约

下面给出[受控仿真](control.md)使用的左右分组和几何参数，长度单位为 m。当前展示不会发送速度指令。

```yaml
left_wheel_names: [front_left_wheel_joint, rear_left_wheel_joint]
right_wheel_names: [front_right_wheel_joint, rear_right_wheel_joint]
wheel_separation: 0.42
wheel_radius: 0.075
```

设 v 为前向线速度（m/s），ω 为偏航角速度（rad/s），r 为轮半径，W_eff 为有效轮距。理想差速近似给出两侧轮速（rad/s）。

```text
ω_left  = (v − ω × W_eff / 2) / r
ω_right = (v + ω × W_eff / 2) / r
```

同侧前后轮共享目标速度，各自反馈实际转角，所以轮轴均独立且没有 mimic。理想两轮差速可以绕轮轴线上的瞬时中心纯滚动。四轮分布在前后两条平行轴线上，转弯时通常会侧滑，实际转角和轮式里程计会有误差。W_eff 可能偏离几何轮距，后续需结合仿真与实机标定。

## 沿着机械臂读 URDF

URDF 用 XML 表示一棵刚体运动树。`robot` 给出整机名 `embodied_bot`。`link` 表示刚体或参考系。`joint` 将父级 `parent` 连接到子级 `child`，每个非根 Link 只有一个父关节。从 `base_footprint` 经 `base_link` 和 `arm_base_link` 向下，六个独立关节依次连接 `arm_link_1` 至 `arm_link_6`，最后连接 `tool0`。

| 类型 | 本模型用途 | 计数 |
| --- | --- | ---: |
| fixed | 底盘基准、基座、传感器、法兰和夹爪安装 | 9 |
| continuous | 四个驱动轮，可连续旋转 | 4 |
| revolute | 机械臂，有角度上下限 | 6 |
| prismatic | 手指，沿指定方向直线移动 | 2 |

共 21 个关节，12 个可动。右指依赖左指，所以独立描述变量有 **11 个**。它们不包含机器人在环境中的定位，也不能直接当成控制器数量或整机在空间中的自由度。

下图每条边标注关节名，箭头指向子 Link。

```text
base_footprint
└─ base_footprint_joint → base_link
   ├─ front_left_wheel_joint  → front_left_wheel_link
   ├─ front_right_wheel_joint → front_right_wheel_link
   ├─ rear_left_wheel_joint   → rear_left_wheel_link
   ├─ rear_right_wheel_joint  → rear_right_wheel_link
   ├─ camera_joint → camera_link
   │  └─ camera_optical_joint → camera_optical_frame
   ├─ lidar_joint → lidar_link
   ├─ imu_joint → imu_link
   └─ arm_mount_joint → arm_base_link
      └─ arm_joint_1 → arm_link_1
         └─ arm_joint_2 → arm_link_2
            └─ arm_joint_3 → arm_link_3
               └─ arm_joint_4 → arm_link_4
                  └─ arm_joint_5 → arm_link_5
                     └─ arm_joint_6 → arm_link_6
                        └─ tool0_joint → tool0
                           └─ gripper_mount_joint → gripper_link
                              ├─ left_finger_joint → left_finger_link
                              ├─ right_finger_joint → right_finger_link
                              └─ grasp_frame_joint → grasp_frame
```

### 原点、轴和限位

`origin xyz` 是以 m 表示的平移，`rpy` 是绕固定 X、Y、Z 轴的滚转、俯仰和偏航角，单位 rad。关节原点指定零位子系相对父系的位姿。`visual` 决定外观，`collision` 定义碰撞近似，`inertial` 给出质量、质心和惯性。后三者的原点都在所属 Link 系中表达。

例如 [arm.xacro](../ros2_ws/src/embodied_description/urdf/arm.xacro) 的上臂坐标原点在肩轴。长 0.20 m 的箱体几何中心和质心沿 Z 偏移 0.10 m，肘轴则沿 Z 偏移 0.20 m。只移动视觉中心不会改变肘轴位置。关节的 `axis` 在局部系中定义，肩部转动后腕部的世界轴向也会改变。

| 关节 | 功能 | 局部轴 | `limit` 范围 rad | 速度 rad/s | 力矩 N·m |
| --- | --- | --- | --- | ---: | ---: |
| arm_joint_1 | 基座旋转 | +Z | ±π | 1.5 | 30 |
| arm_joint_2 | 肩俯仰 | +Y | ±π/2 | 1.2 | 40 |
| arm_joint_3 | 肘俯仰 | +Y | ±2.2 | 1.2 | 35 |
| arm_joint_4 | 腕滚转 | +X | ±π | 1.5 | 15 |
| arm_joint_5 | 腕俯仰 | +Y | ±π/2 | 1.5 | 15 |
| arm_joint_6 | 末端滚转 | +X | ±π | 2.0 | 10 |

肩轴到法兰的分段长度之和为 0.51 m。关节限制和姿态都会影响实际可达区域。位置上下限、最大速度和最大力矩仅是初始建模参数，未经动力学或电机选型验证。

- **URDF 零位**使上臂朝上、前臂朝前，法兰中心位于地面系 (0.25, 0, 0.505)。腕部第四轴和第六轴此时共轴。
- **展示姿态**使用关节状态发布器的 `zeros.*` 参数，将六轴设为 (0, 0.38, −0.68, 0, 0.58, 0) rad。此时 `tool0` 约在 (0.3108, 0, 0.5337)，该点的几何雅可比矩阵秩为 6。滑块分辨率会带来微小舍入。
- **受控仿真**从 URDF 零位接管，演示采用[收纳与准备姿态](control.md)。GUI 的 Center 返回展示姿态。

### 法兰和夹爪

`tool0` 是法兰端面基准，+X 指向工具伸出方向。更换工具时可以保留完整的机械臂链。[gripper.xacro](../ros2_ws/src/embodied_description/urdf/gripper.xacro) 将掌体固定到该坐标系，`grasp_frame` 在掌体系 (0.0775, 0, 0)，对应两指长度中点之间的位置。

左右指的轴分别为 +Y 和 −Y，右指的 `mimic` 引用左指，倍率为 1，偏移为 0。单指位移 q 在 0 至 0.04 m 之间，速度限值 0.08 m/s，力限值 25 N。两指中心为 ±(0.006 + q)，减去 0.012 m 指宽得到净开口 2q。闭合时内侧面相接，展示时开口 52 mm，全开时 80 mm。

Jazzy 的状态发布器读取 Mimic 关系。GUI 只给主动指提供滑块，`/joint_states` 中两指位置相同，TF 中两者沿反向轴运动。[Task 04 实测](simulation.md)中 DART 未建立此物理约束。[受控模式](control.md)使用 gz_ros2_control 驱动从动轴，独立检查两侧手指的物理位姿。

### 光学坐标系

[sensors.xacro](../ros2_ws/src/embodied_description/urdf/sensors.xacro) 的 `camera_optical_frame` 位于相机前表面中心 (0.280, 0, 0.121)。相对于相机机身的 `rpy` 为 (−π/2, 0, −π/2)。矩阵三列依次是光学 X、Y、Z 在机身系中的方向。

```text
R = Rz(−π/2) Rx(−π/2) = [ 0   0   1 ]
                         [−1   0   0 ]
                         [ 0  −1   0 ]
```

因此 X 向右、Y 向下、Z 向前。LiDAR 水平固定在前甲板，后方机械臂可能遮挡部分视野。此阶段只定义安装关系，无扫描、图像或 IMU 数据。

## 从 Xacro 到可视化

`xacro:include` 按总装文件的相对路径载入各部件。`xacro:property` 保存尺寸，`xacro:macro` 用父级名称、安装位置和几何参数生成结构。四个轮子共用 `drive_wheel`，用 `corner` 生成各自的名称，用 `longitudinal` 和 `lateral` 的正负号分别选择半轴距和半轮距的方向。修改参数只需维护一份源模型，展开出的普通 URDF 供解析器消费。

[inertials.xacro](../ros2_ws/src/embodied_description/urdf/inertials.xacro) 统一计算均匀实心几何体的质心惯量，单位 kg·m²。主轴系下非对角项为零。

| 形状 | 质心主惯量 |
| --- | --- |
| 长方体 | Ixx = m(y²+z²)/12，Iyy = m(x²+z²)/12，Izz = m(x²+y²)/12 |
| 沿局部 Z 的圆柱 | Ixx = Iyy = m(3r²+h²)/12，Izz = mr²/2 |

箱体在底盘系的对角惯量约为 (0.120000, 0.220333, 0.316333)。按 `R I Rᵀ` 转至轮系后，单轮对角惯量为 (0.0007875, 0.00140625, 0.0007875)，轴向分量对应 Y。仿真器根据这些量求解角加速度。零惯量、错误的轴向或不合理的质心都会影响动力学结果。测试检查矩阵正定、主惯量三角不等式以及理论公式，实际硬件质量分布仍需测量。

### 空载静态支撑检查

从展开的 URDF 读取 17 个实体的质量及 `inertial` 原点。用各姿态的正向运动学将局部质心变换到 `base_link`，按 `p = Σ(mᵢ pᵢ) / Σmᵢ` 求整机质心，再转到 `base_footprint`。四个理想接地点取轮心正下方，围成 X 在 ±0.18 m、Y 在 ±0.21 m 内的矩形。投影取质心的前两项，最近边距为 `min(0.18 − |x|, 0.21 − |y|)`。测试遇到边距非正会报告姿态和质心并失败。

下表按关节 1 至 6 排列，各姿态均在限位内，四轮转角为零，单指位移为 0.026 m。质心和边距以地面系为准，数值取自[静态测试](../ros2_ws/src/embodied_description/test/test_description.py)，可按[开发指南](development.md#测试和调试)复算。

| 姿态 | 六轴角度（rad） | 质心 (x, y, z)（m） | 最近边距（m） |
| --- | --- | --- | ---: |
| 展示 | (0, 0.38, −0.68, 0, 0.58, 0) | (0.022842, 0, 0.173322) | 0.157158 |
| 收纳 | (0, −0.70, 0.88, 0, 1.10, 0) | (−0.009624, 0, 0.156387) | 0.170376 |
| 前伸 | (0, 1.35, −1.35, 0, 0, 0) | (0.041874, 0, 0.147604) | 0.138126 |
| 左伸 | (π/2, 1.35, −1.35, 0, 0, 0) | (−0.010765, 0.052639, 0.147604) | 0.157361 |

四个投影均在矩形内。前伸时质心向前移动，距前边界最近。这组样本未提示需要移动臂座。结论仅适用于理想水平地面和空载准静态姿态，未覆盖实际接触、负载、斜坡、颠簸、加减速或快速转向。

### 展示数据流

```text
Xacro → URDF 字符串 → robot_state_publisher 的 robot_description 参数
                             ├→ /robot_description → RViz2 和关节状态发布器
GUI 或无图形发布器 → /joint_states ┘
robot_state_publisher → /tf_static 与 /tf → RViz2
```

[display.launch.py](../ros2_ws/src/embodied_description/launch/display.launch.py) 从安装空间定位资源，用 Xacro 的 Python API 展开模型，再显式传递字符串。`use_gui` 控制两个关节状态发布器互斥启动，`use_rviz` 独立控制窗口。`use_sim_time` 默认关闭，没有 `/clock` 时保持默认值。固定关节通过 `/tf_static` 发布，可动关节随 `/joint_states` 更新。RViz2 用 Transient Local 订阅模型，固定参考系为 `base_footprint`。GUI 滑块只改变展示状态。

## 实际运行和排查

在仓库根目录执行以下命令。依赖安装方法见[开发指南](development.md#环境配置)。

```bash
scripts/setup_env.sh
scripts/build.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch embodied_description display.launch.py
```

在 GUI 中依次拖动四个轮轴、六个机械臂关节和 `left_finger_joint`。若窗口较小，向下滚动到最后一个滑块。可先关闭 Joint State Publisher 窗口，再在终端按 Ctrl+C 结束 Launch。

在另一个加载上述两层环境的终端执行检查。`tf2_echo` 会持续输出，用 Ctrl+C 结束。

```bash
ros2 node list
ros2 topic list
ros2 topic info /robot_description
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link tool0
```

展开**安装空间**中的模型，并在子 Shell 退出时清理临时文件。

```bash
(
  set -e
  temp_dir="$(mktemp -d)"
  trap 'unlink "$temp_dir/robot.urdf" && rmdir "$temp_dir"' EXIT
  share="$(ros2 pkg prefix --share embodied_description)"
  xacro "$share/urdf/embodied_bot.urdf.xacro" -o "$temp_dir/robot.urdf"
  check_urdf "$temp_dir/robot.urdf"
)
```

关闭之前的展示后，可单独启动无图形模式，或直接执行包含无图形集成测试的完整测试脚本。

```bash
ros2 launch embodied_description display.launch.py use_rviz:=false use_gui:=false
# Ctrl+C 结束后
scripts/test.sh
```

| 现象 | 检查方法 |
| --- | --- |
| 找不到 Xacro 或包资源 | 检查 `command -v xacro`、`ros2 pkg prefix --share embodied_description`。重新构建并加载 install 环境。 |
| RViz2 不显示模型 | 先检查 Fixed Frame 和 `/robot_description`，再检查 `/joint_states` 是否持续发布。WSL2 下确认 WSLg 与 DISPLAY 可用。 |
| 初次查询没有 TF | 等待 DDS 发现，核对域编号、是否收到关节状态、是否误开仿真时钟。 |
| 手指只有一个滑块 | 预期行为。观察两个 JointState 数值，并分别查看两指相对掌体的 TF。 |
| 颜色细节不明显 | 部分 Jazzy RViz2 版本会在同一 Link 的多个 Visual 上使用首个材质，检查轮毂时也可结合轮系 TF。 |

## 推荐源码阅读顺序与验证范围

从总装文件开始，按 `materials.xacro` → `inertials.xacro` → `base.xacro` → `arm.xacro` → `gripper.xacro` → `sensors.xacro` 阅读。对照 Launch 和 RViz 配置追踪模型如何显示，最后查看[静态与运动学测试](../ros2_ws/src/embodied_description/test/test_description.py)和[真实启动测试](../ros2_ws/src/embodied_description/test/test_display_launch.py)。

静态测试在零位、上述四个姿态及一个基座和腕部旋转姿态检查离地与部分非相邻包围盒。除地面系三轴外，还沿两个碰撞体各自的局部轴比较投影，减少折叠时的误报。启动测试在隔离域中等待实际描述、关节状态、固定变换与多个时间戳的动态变换。抽样检查未覆盖全部自碰撞、动态稳定性、轨迹规划、物理接触或真实机器人动力学。
