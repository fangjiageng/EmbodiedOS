# EmbodiedBot V0.1 建模与调试

EmbodiedBot 是通用移动操作机器人的参考模型。当前可以在 RViz2 中查看结构、摆动六轴机械臂、观察双指同步开合。尺寸和质量是设计估计，未经硬件测量。唯一模型入口为 [embodied_bot.urdf.xacro](../ros2_ws/src/embodied_description/urdf/embodied_bot.urdf.xacro)。

![WSLg 上的 RViz2 实际展示姿态](embodied_bot_rviz.png)

## 先看装配关系

在机器人前方观察，RGB-D 模组贴在底盘前壁，水平雷达位于前甲板。机械臂从靠后的底座向前伸出。驱动轮轴线在箱体中心前方，后方用一颗球近似支撑点。机器人主体采用右手系，X 向前，Y 向左，Z 向上。下表中的位置均相对地面参考系 `base_footprint`，尺寸和位置单位为 m，质量为 kg。

| 组件 | 几何与安装位置 | 质量 |
| --- | --- | ---: |
| `base_link` | 0.45 × 0.35 × 0.15，中心 (0, 0, 0.135)，底面离地 0.060 | 10.00 |
| 左、右驱动轮 | 半径 0.075，宽 0.035，中心 (0.07, ±0.20, 0.075) | 各 0.50 |
| `caster_link` | 球半径 0.03，中心 (−0.17, 0, 0.03) | 0.12 |
| `arm_base_link` | 圆柱半径 0.073，高 0.05，安装面中心 (−0.06, 0, 0.21) | 0.65 |
| `arm_link_1` | 肩座，圆柱半径 0.050，高 0.100 | 0.65 |
| `arm_link_2` | 上臂，0.055 × 0.055 × 0.200 | 0.95 |
| `arm_link_3` | 前臂，0.150 × 0.050 × 0.050 | 0.75 |
| `arm_link_4` | 腕滚转段，半径 0.032，长 0.075 | 0.38 |
| `arm_link_5` | 腕俯仰段，半径 0.025，长 0.050 | 0.27 |
| `arm_link_6` | 末端法兰，半径 0.027，长 0.035 | 0.20 |
| `gripper_link` | 掌体，0.040 × 0.110 × 0.045 | 0.28 |
| 左、右手指 | 0.075 × 0.012 × 0.026 | 各 0.06 |
| `camera_link` | 0.030 × 0.116 × 0.040，中心 (0.24, 0, 0.161) | 0.14 |
| `lidar_link` | 半径 0.047，高 0.080，中心 (0.162, 0, 0.250) | 0.24 |
| `imu_link` | 仅标记安装位置 (0, 0, 0.135)，方向与底盘相同 | 已计入箱体 |

底盘含轮和支撑共 11.12 kg，机械臂含基座 3.85 kg，夹爪 0.40 kg，相机和雷达 0.38 kg，总计 **15.75 kg**。轮毂、轴盖和镜头等外观细节的质量归入各自主体。模型共有 21 个 Link，其中 16 个实体、5 个纯坐标系。

### 为什么轮距为 0.40 m

以建议值 0.38 m 计算，单侧间隙为 `(0.38 − 0.035 − 0.35) / 2 = −0.0025 m`。轮胎会穿入箱体 2.5 mm。改为 0.40 m 后每侧留出 7.5 mm。轮毂延伸到箱体表面。轮心高度等于半径，球顶与箱底都在 0.06 m。

[base.xacro](../ros2_ws/src/embodied_description/urdf/base.xacro) 中左右轮的关节轴都是局部 +Y。圆柱默认轴为 Z，所以实体绕 X 旋转 −π/2，惯性系同步旋转。正角速度绕 +Y，轮底相对轴心的速度指向 −X，无滑动时车体向 +X 前进。固定支撑球目前只有几何和质量意义，Task 04 还需检查滚动自由度、摩擦和接触。

## 沿着机械臂读 URDF

URDF 用 XML 表示一棵刚体运动树。`robot` 给出整机名 `embodied_bot`。`link` 表示刚体或参考系。`joint` 将父级 `parent` 连接到子级 `child`，每个非根 Link 只有一个父关节。从 `base_footprint` 经 `base_link` 和 `arm_base_link` 向下，六个独立关节依次连接 `arm_link_1` 至 `arm_link_6`，最后连接 `tool0`。

| 类型 | 本模型用途 | 计数 |
| --- | --- | ---: |
| fixed | 底盘基准、支撑球、基座、传感器、法兰和夹爪安装 | 10 |
| continuous | 左右驱动轮，可连续旋转 | 2 |
| revolute | 机械臂，有角度上下限 | 6 |
| prismatic | 手指，沿指定方向直线移动 | 2 |

共 20 个关节，10 个可动。右指依赖左指，所以独立描述变量有 **9 个**。它们不包含机器人在环境中的定位，也不能直接当成控制器数量或整机在空间中的自由度。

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

- **URDF 零位**使上臂朝上、前臂朝前，法兰中心位于地面系 (0.25, 0, 0.56)。腕部第四轴和第六轴此时共轴。
- **展示姿态**使用关节状态发布器的 `zeros.*` 参数，将六轴设为 (0, 0.38, −0.68, 0, 0.58, 0) rad。此时 `tool0` 约在 (0.3108, 0, 0.5887)，该点的几何雅可比矩阵秩为 6。滑块分辨率会带来微小舍入。
- **Home Pose** 待未来控制阶段结合实际约束再选定。GUI 的 Center 返回展示姿态。

### 法兰和夹爪

`tool0` 是法兰端面基准，+X 指向工具伸出方向。更换工具时可以保留完整的机械臂链。[gripper.xacro](../ros2_ws/src/embodied_description/urdf/gripper.xacro) 将掌体固定到该坐标系，`grasp_frame` 在掌体系 (0.0775, 0, 0)，对应两指长度中点之间的位置。

左右指的轴分别为 +Y 和 −Y，右指的 `mimic` 引用左指，倍率为 1，偏移为 0。单指位移 q 在 0 至 0.04 m 之间，速度限值 0.08 m/s，力限值 25 N。两指中心为 ±(0.006 + q)，减去 0.012 m 指宽得到净开口 2q。闭合时内侧面相接，展示时开口 52 mm，全开时 80 mm。

Jazzy 的状态发布器读取 Mimic 关系。GUI 只给主动指提供滑块，`/joint_states` 中两指位置相同，TF 中两者沿反向轴运动。Task 04、05 仍需验证仿真约束和硬件控制的联动机制。

### 光学坐标系

[sensors.xacro](../ros2_ws/src/embodied_description/urdf/sensors.xacro) 的 `camera_optical_frame` 位于相机前表面中心 (0.255, 0, 0.161)。相对于相机机身的 `rpy` 为 (−π/2, 0, −π/2)。矩阵三列依次是光学 X、Y、Z 在机身系中的方向。

```text
R = Rz(−π/2) Rx(−π/2) = [ 0   0   1 ]
                         [−1   0   0 ]
                         [ 0  −1   0 ]
```

因此 X 向右、Y 向下、Z 向前。LiDAR 水平固定在前甲板，后方机械臂可能遮挡部分视野。此阶段只定义安装关系，无扫描、图像或 IMU 数据。

## 从 Xacro 到可视化

`xacro:include` 按总装文件的相对路径载入各部件。`xacro:property` 保存尺寸，`xacro:macro` 用父级名称、安装位置和几何参数生成结构。左右驱动轮共用 `drive_wheel`，传入不同的 `sign`，表达式 `${sign*track/2}` 将轮距转换为侧向坐标。修改参数只需维护一份源模型，展开出的普通 URDF 供解析器消费。

[inertials.xacro](../ros2_ws/src/embodied_description/urdf/inertials.xacro) 统一计算均匀实心几何体的质心惯量，单位 kg·m²。主轴系下非对角项为零。

| 形状 | 质心主惯量 |
| --- | --- |
| 长方体 | Ixx = m(y²+z²)/12，Iyy = m(x²+z²)/12，Izz = m(x²+y²)/12 |
| 沿局部 Z 的圆柱 | Ixx = Iyy = m(3r²+h²)/12，Izz = mr²/2 |
| 球体 | Ixx = Iyy = Izz = 2mr²/5 |

例如车轮沿自身轴的惯量为 0.00140625 kg·m²。旋转惯性坐标系后，该分量对应轮系 Y 轴。仿真器根据这些量求解角加速度。零惯量、错误的轴向或不合理的质心都会影响动力学结果。测试检查矩阵正定、主惯量三角不等式以及理论公式，实际硬件质量分布仍需测量。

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

在 GUI 中拖动左右轮、六个机械臂关节和 `left_finger_joint`。若窗口较小，向下滚动到最后一个滑块。可先关闭 Joint State Publisher 窗口，再在终端按 Ctrl+C 结束 Launch。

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

静态测试在零位、展示位和一个基座及腕部旋转姿态检查离地与部分非相邻包围盒。启动测试在隔离域中等待实际描述、关节状态、固定变换与多个时间戳的动态变换。抽样检查未覆盖全部自碰撞、稳定性、轨迹规划、物理接触或真实机器人动力学。
