# Task 13 · 点一下图像，机械臂看见的点在哪里？

![真实腕部 RGB-D 冻结帧，点击中排中央，黄框是实际 5×5 取样区域](../data/examples/task13/selected.png)

**先做一次只读查询。** 在仓库根目录且已构建的终端运行。快照名就是 `frame_key`，由本次接收会话和整数纳秒时间组成。该文件包含原始 RGB、米制深度、三路时间戳、相机模型和拍摄时刻的外参。命令退出后仍能重查。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
frame=data/examples/task13/observe/aa5e0ebf7590-249534000000.npz
ros2 run embodied_perception camera query "$frame" 320 260
```

结果应为 `base ≈ [0.619540, 0, 0.175250]` m，`history=true`。这是从相机看到的靶块上表面。夹爪要到哪里还取决于物体形状、可抓面、姿态、TCP 偏移和净空。不要把这个坐标直接送给运动接口。

## 1. 坐标系和本机链路

`T_A_B` 把 B 系中的列向量变换到 A 系，右侧先作用。长度用 m，角度用 rad，像素列 u 向右、行 v 向下，数组下标为 `[v, u]`。下图箭头表示数据或点的变换方向。

```mermaid
flowchart LR
  UV["RGB 原始像素 u,v"] --> K["K 反投影"]
  D["深度光学系 D = C<br/>轴深 Z"] --> K
  K --> C["C wrist_optical_frame<br/>右、下、前"]
  C -->|"T_F_C 固定安装"| F["F tool0 法兰"]
  F -->|"arm_link_6 到 arm_link_1<br/>同刻 T_B_F(t)"| B["B arm_base_link"]
  F -->|"局部 +X 77.5 mm"| G["grasp_frame TCP"]
  B -->|"刚性安装"| L["base_link"]
  L --> P["base_footprint"]
  P -->|"只供评测"| W["W Gazebo 世界"]
  Board["board 靶面几何"] -->|"只供评测"| W
  W -->|"inverse(T_W_B)"| Ref["独立基座参考"]
```

沿用 [Task 08](sensors.md) 的同一个 RGB-D 源。默认底盘相机光心在 `camera_link` 前方 15 mm，低于工作台。`calibration:=true` 选择 [Task 09](arm_kinematics.md) 的 `arm_lab:=true`，仿真镜头移至腕部。保留的车体外壳和 `camera_optical_frame` 均不参与定位。腕部是虚拟安装，没有新增质量和碰撞体。

- [sensors.xacro](../ros2_ws/src/embodied_simulation/config/sensors.xacro) 把传感器放在法兰局部 (0,0,0.095)，沿法兰 +X 看。URDF 光学固定关节 RPY=(−π/2,0,−π/2)。Gazebo 合并固定关节后，最终 SDF 里 `rgbd` 属于 `arm_link_6`，局部 pose=(0.035,0,0.095,0,0,0)，首项正好是末节至 `tool0` 的 35 mm。这与 ROS 光学旋转是两个不同约定，反投影后不再补转。
- C 的三根轴在 F 中分别指向 −Y、−Z、+X。`T_B_C(t) = T_B_F(t) @ T_F_C`。六个转动关节出现在动态 TF，末节到法兰、法兰到光心是固定边。`lookup_transform('arm_base_link','wrist_optical_frame',t)` 使用图像采集时间。参考[按时间查询 tf2](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Tutorials/Intermediate/Tf2/Learning-About-Tf2-And-Time-Cpp.rst)。
- B 在 `base_link` 中为 (−0.06,0,0.06)，后者在 `base_footprint` 中高 0.095。独立参考从最终 SDF 追溯这两条合并边。Gazebo 发布的模型世界位姿再乘链接局部位姿。观测轮 B 的世界平移约 (−0.059999665,0,0.154999148)。桌面法向与 B 的 +Z 在本次安装下平行，水平误差取 XY 范数，竖直误差取 |dz|。
- 实测零位光心在 B 中为 (0.310,0,0.445)，只能看到桌沿和三块高位靶。经受管 `stowed → observe` 后光心变为 (0.34909249,0,0.37917283)，腕俯角 0.61。当前布局 18 个面都可见，中央、左右、近远端均未被机械臂遮挡。相机角度不随底盘外壳改变。

本机 Ubuntu 24.04.4 WSL2、ROS 2 Jazzy、Gazebo Harmonic 8.15.0、ros_gz_bridge 1.0.25、tf2 0.36.23、OpenCV 4.6.0、cv_bridge 和 image_geometry 4.1.0。未安装 depth_image_proc。沿用 Task 08 带步幅和字节序的数组读取，不需要额外注册节点。CI 入口仍用 `scripts/setup_env.sh`、`scripts/build.sh` 和 `scripts/test.sh`。

### 数据从哪里来

实测日志 `data/runs/task13/board`。频率按仿真时间计算，TF 行合并两路消息，静态帧只需持久发布一次。R 表示 Reliable，BE 表示 Best Effort，TL 表示 Transient Local，其他均为 Volatile。

| 话题 | 类型与内容 | 发布节点 | 频率 Hz、QoS |
|---|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image，rgb8，640×480 | sensor_bridge | 15.001 R |
| `/camera/depth/image_raw` | sensor_msgs/Image，32FC1，640×480 | sensor_bridge | 15.001 R |
| `/camera/camera_info` | sensor_msgs/CameraInfo，三路同为 wrist_optical_frame | sensor_bridge | 15.001 BE |
| `/clock` | rosgraph_msgs/Clock，仿真时钟 | clock_bridge | 999.49 R |
| `/joint_states` | sensor_msgs/JointState，含六轴 | joint_state_broadcaster | 99.98 R/TL |
| `/tf` | tf2_msgs/TFMessage，关节与底盘 | robot_state_publisher、base_controller | 合计约 63，R、R/TL |
| `/tf_static` | tf2_msgs/TFMessage，安装链 | robot_state_publisher | 持久 R/TL |

[桥接配置](../ros2_ws/src/embodied_simulation/config/sensors.yaml)只有一份 CameraInfo。三路来源是同一 `/bot/rgbd` 传感器，SDF 只有一个原点、成像平面和水平视场。配准另有第 3 节的实体轮廓实测。首次临时探针给大图也用 BE，6 秒墙钟只收到 11 帧 RGB，三路交集为零。改为发布端匹配的可靠订阅后，代表窗口各收到 60 帧，三路精确交集 59 组。三路共同时间上的 RGB 和深度时间差最小、中位、P95、最大均为 0 ms，未匹配的首尾样本不补齐。抓帧程序按相同整数纳秒配对，允许偏差为零。

[Reader](../ros2_ws/src/embodied_perception/embodied_perception/frames.py) 每个时间戳只保留一组，最多 8 组。CameraInfo 每帧重验。只允许已核对的发布端组合及唯一时钟。ROS 图只能核对端点，不能替代物理标定。只将规定的父子链写入本地 tf2 Buffer，拒绝错误父帧、无效四元数、静态与动态边混用。等动态边覆盖拍摄时刻，有限等待，禁止回退到最新 TF。时间回跳清除动态缓存、配对和会话。静态边不按旧发布时间判失效。仿真年龄上限 300 ms，时钟无进展 500 ms 墙钟拒绝，TF 等待上限 1 s，整体抓帧默认 15 s。

## 2. E1 · 从像素一步步算到米

实际 CameraInfo 的 K 和 P 左侧 3×3 相同，fx=fy=554.2562584 px，cx=320，cy=240。640/(2 tan 30°)=554.256，符合 60° 水平视场。模型 `plumb_bob`，五个 D 系数为 0，R=I，P 最后一列为 0，binning 和 ROI 为默认全图。这里原始像素和校正像素等价。只接受这个经过验证的像素空间，拒绝特殊畸变、非单位 R、裁剪、重采样和非零基线。参见 [CameraInfo 的字段定义](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/CameraInfo.msg)。

```text
                       像素平面                   被观察点
                          │                         ● P
                          │                     ／  │
                   u=380  ●                 ／      │ X = 0.08 m
                      ／  │             ／          │
    光心 O ●──────────────┼─────────────────────────┘ 光轴 +Z
                f=600 px  cx=320            Z = 0.8 m
           从 O 到 P 的斜线长度才是视线距离
```

这是单测的水平截面。若 cy=240，v=270，另有 Y=0.04 m，三维斜距约 0.805 m。Z=0.4 m 时横移 10 px 对应 6.67 mm，Z=0.8 m 时对应 13.33 mm。射线归一化时要乘 `Z/ray_z` 才能恢复轴深对应的点。

本机按 [REP-118](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0118.rst) 解码 32FC1 米制轴深。零位高靶前面沿视轴距光心 0.84−0.25=0.590 m，三处实测约 0.590 m，对应的视线斜距分别为 0.659、0.628、0.659 m。16UC1 毫米转米仅做了含行填充、大端数据的单测。本次没有使用 16 位仿真深度。

**真实算例**。图像时间 249.534 s，点选原图 (320,260)。取 `depth[258:263,318:323]`，25/25 有效，原始中心深度 0.338492334 m，中位数相同，MAD 为 0.000832 m。局部平面与射线交点的轴深 Z=0.338492312 m。

```text
X = (320 − 320) × Z / 554.2562584 = 0
Y = (260 − 240) × Z / 554.2562584 = 0.01221429 m
p_C = (0, 0.01221429, 0.33849231) m

                 ⎡  0  −0.57286746   0.81964802 ⎤
R_B_C          = ⎢ −1   0            0          ⎥
                 ⎣  0  −0.81964802  −0.57286746 ⎦
R_B_C @ p_C    = (0.27044738, 0, −0.20392265) m
t_B_C          = (0.34909249, 0,  0.37917283) m
p_B            = (0.61953987, 0,  0.17525018) m
```

M2 物理上表面中心参考约 (0.620000,0,0.175001) m。整数点选相距约 0.523 mm。评测使用四边形对角线交点 (319.500,259.202)，对应 (0.620349,0.000306,0.175251) m，误差 0.528 mm。两个输入像素不同。点要加平移，方向向量只乘旋转。同一组参数往返投影可相互抵消系统偏差，不能用零像素往返误差证明物理准确。

| 同一顶面像素 | Z，m | 相机三维点，m | 基座三维点，m |
|---|---:|---|---|
| (320,260) | 0.338492 | (0,0.012214,0.338492) | (0.619540,0,0.175250) |
| (330,260) | 0.338492 | (0.006107,0.012214,0.338492) | (0.619540,−0.006107,0.175250) |
| (320,268) | 0.331981 | (0,0.016771,0.331981) | (0.611592,0,0.175245) |

当前位置横向每像素约 0.611 mm。图像向右使光学 X 增大，对应基座 −Y。向下使光学 Y 增大，但斜看桌面时 Z 也变小，基座 X 在减小，表面高度几乎不变。

## 3. E2～E5 · 独立验证

![18 个从渲染图提取的标记中心，黄色短线为 RGB 边缘，蓝色短线为深度跳变](../data/examples/task13/points.png)

### E2 配准与边缘

[标定布局](../ros2_ws/src/embodied_simulation/launch/simulation.launch.py)只改临时世界副本，保留原来的工作台，移去托盘、方块与圆柱。15 个洋红盒子为 26×26×10 mm，桌面 z=0.320 m，顶面 z=0.330 m。3 个青色高靶在独立支座上，取朝向相机的前面中心，世界 x=0.840 m、z=0.385 m。视觉和碰撞使用同一尺寸与安装位姿。近、中、远三排分别为 N、M、F，高位为 H。

当前输入按验证过的同光心模式取同一像素。扫描靶面中心所在行的左右外轮廓，在 ±4 px 范围内找相邻深度差超过 8 mm 的阶跃。36 条候选边中，28 条可定量对比，测得 RGB 与深度跳变偏移均为 0 px。另 8 条近、中排侧边没有越过阈值，结果文件中为 null，未当作零误差。配准通过要求至少 9 条可比边、至少 3 个不同组、各偏移 ≤1 px。这只验证当前 Gazebo 模式。不同光心、裁剪或分辨率改变时直接拒绝，未开发双相机重投影。

| 像素 | 5×5 结果 | 原因 |
|---|---|---|
| (290,40) | 1.922582 m | 倾斜的远处地面，局部逆深度拟合连续 |
| (303,40) | MIXED_DEPTH | 前后两面混在同一窗口，拒绝输出三维点 |
| (320,40) | 0.537027 m | 高位靶前面 |

`--radius 0` 仅取中心一像素，无法发现旁边的遮挡边界。默认半径 2，窗口到图像边缘时裁切，记录实际矩形 `[左,上,宽,高]`。0、负、NaN、Inf 和超出 [0.05,8] m 的样本均无效。窗口必须全部有效，中心缺失不补值。针孔模型中，平面满足 `1/Z=a(u−u₀)+b(v−v₀)+c`，在目标射线上取 `1/c`。全部样本的最大深度残差超过 1 mm 或极差超过中位数 4% 就拒绝。初版用绝对极差误拒远处斜面，现场发现地面每行变化约 10 mm，改用局部几何一致性。拟合只使用邻域深度，未使用外部参考修正坐标。

### E3 独立参考和误差

事先设定 18 点全部有效、三维 RMSE ≤2 mm、单点最大 ≤3 mm、最大竖直误差 ≤2 mm。最远验证轴深约 0.59 m，像素尺度约 1.06 mm/px。以单轴约一像素、深度及表面取样约 0.5 mm、参考与基座稳定余量约 0.5 mm 为工程预算，再以单点上限约束离群误差。实际参考用固定底盘的实测位姿，前后两帧间隔不超过 40 ms，两次刚体矩阵逐元素差不超过 1e−5。它不是相机硬件的噪声规格。

[Task 12](pick_and_place.md) 中净开口 76 mm、方块 60 mm，理想每侧余 8 mm。闭合轴沿基座 X，扣 0.5 mm 路径跟踪预算、1 mm 底盘漂移预算、2 mm 预留后余 4.5 mm。竖直方向以 6.5 mm 指尖净空扣 0.5 mm 跟踪、1 mm 支撑误差和 3 mm 预留后余 2 mm。这些是本次预设预算。实测 |dx| 最大约 0.508 mm，|dz| 最大 0.361 mm，表面定位落在预算内。侧桌的可见性、目标中心、夹持姿态和跟踪误差尚需另行验证。

**数据隔离**。常规 [Reader](../ros2_ws/src/embodied_perception/embodied_perception/frames.py) 没有 Gazebo 位姿或命令通路。[参考程序](../scripts/camera_reference.py) 仅读最终 SDF 与 `/world/manipulation_lab/pose/info`，按时间夹住拍摄时刻并选最近帧。零位照片 159.134 s 对应 159.127～159.144 s，观察位 249.534 s 对应 249.522～249.539 s。使用 `inverse(T_W_B) @ T_W_board @ p_board` 得到参考。`p_board` 从各靶碰撞盒的几何尺寸和表面法向计算。相机外参、参考点与检测像素分开保存。两路仍共享仿真时间、机器人安装几何和 Gazebo 世界，无法证明真实硬件标定精度。

[离线评测](../scripts/camera_evaluate.py) 从真实 RGB 的颜色与边界提取面，取两条对角线的交点。透视投影保持直线交点，二维包围框中心可能有偏差。按行和列编号，整行不完整时记录失败。首次高靶前面与一块背光侧面同色，六边形轮廓使 H 行全部被拒，保留 `data/runs/task13/initial.json`。修正后从六边形中提取正面的两条水平边。没有投影参考坐标生成像素，也没有用参考残差拟合模型。

下表的 u、v 以像素为单位，Z 和误差均为 mm。`Δ=估计−参考`。18 点均为同一帧，均取 25/25 个有效样本。完整逐点坐标、失败原因、分组、扰动与恢复见 [results.json](../data/examples/task13/results.json)。

| ID | u | v | Z | dx | dy | dz | 三维误差 |
|---|---:|---:|---:|---:|---:|---:|---:|
| H0 | 113.109 | 40.016 | 537.035 | 0.278 | 0.462 | 0.346 | 0.641 |
| H1 | 319.500 | 40.016 | 537.035 | 0.278 | 0.484 | 0.346 | 0.657 |
| H2 | 525.394 | 40.000 | 537.027 | 0.278 | 0.991 | 0.360 | 1.090 |
| N0 | 70.543 | 415.759 | 244.952 | 0.369 | 0.247 | 0.180 | 0.479 |
| N1 | 194.974 | 415.974 | 244.858 | 0.255 | 0.234 | 0.180 | 0.390 |
| N2 | 319.500 | 415.759 | 244.952 | 0.369 | 0.221 | 0.180 | 0.466 |
| N3 | 444.026 | 415.974 | 244.858 | 0.255 | 0.208 | 0.180 | 0.375 |
| N4 | 568.457 | 415.759 | 244.952 | 0.369 | 0.195 | 0.180 | 0.455 |
| M0 | 58.048 | 259.048 | 339.284 | 0.507 | 0.352 | 0.250 | 0.666 |
| M1 | 188.904 | 259.048 | 339.284 | 0.507 | 0.250 | 0.250 | 0.618 |
| M2 | 319.500 | 259.202 | 339.156 | 0.350 | 0.306 | 0.250 | 0.528 |
| M3 | 450.096 | 259.048 | 339.284 | 0.507 | 0.362 | 0.250 | 0.671 |
| M4 | 580.952 | 259.048 | 339.284 | 0.507 | 0.260 | 0.250 | 0.622 |
| F0 | 60.339 | 145.898 | 469.961 | 0.004 | 0.170 | 0.346 | 0.386 |
| F1 | 189.797 | 145.898 | 469.961 | 0.004 | 0.401 | 0.346 | 0.530 |
| F2 | 319.500 | 145.800 | 470.118 | 0.196 | 0.424 | 0.347 | 0.582 |
| F3 | 449.203 | 145.898 | 469.961 | 0.004 | 0.447 | 0.346 | 0.565 |
| F4 | 578.661 | 145.898 | 469.961 | 0.004 | 0.678 | 0.346 | 0.762 |

三轴平均偏差为 (+0.280,+0.372,+0.274) mm，本批次各轴平均绝对误差与其相同。三维 RMSE 为 0.605 mm，最差 H2 为 1.090 mm，位于右上方。偏差同号，保留像素量化和渲染约定的影响，未减去样本均值。中心 6 点 RMSE 为 0.584 mm，边缘 12 点为 0.615 mm，边缘定义为 |u−320|≥200 或 |v−240|≥160。N/M/F/H 各组 RMSE 分别为 0.435、0.623、0.578、0.823 mm。

### E4 基座横向偏移

只在离线副本中令 `t_B_C_test = t_B_C + [0,0.020,0]` m。保持像素、深度、参考和旋转不变。真实 TF、模型和快照均未编辑。恢复时重新加载原文件，逐点结果与基线相同。

| 情况 | 平均偏差 XYZ，mm | 三维 RMSE，mm | 最大，mm | 验收 |
|---|---|---:|---:|---|
| 标称 | +0.280 / +0.372 / +0.274 | 0.605 | 1.090 | PASS |
| 沿基座 +Y 20 mm | +0.280 / +20.372 / +0.274 | 20.377 | 20.996 | FAIL，符合预期 |
| 恢复 | +0.280 / +0.372 / +0.274 | 0.605 | 1.090 | PASS |

每个测量位置移动 (0,+20,0) mm。原来就有带符号残差，距离模长的增量会随点变化。若沿光学 +X 移动 20 mm，观察位对应基座 −Y，方向相反。

### E5 拍摄时间与腕部姿态

同一个高靶在两个允许的静止姿态都可见。零位三点独立 RMSE 为 0.887 mm。

| 面 | 零位与观察位重复定位差，mm | 误用零位外参处理观察位照片，mm |
|---|---:|---:|
| H0 | 0.374 | 412.187 |
| H1 | 0.323 | 412.187 |
| H2 | 0.317 | 412.201 |

第二列比较两次实测位置。第三列仅在离线副本拿另一时刻的实测外参作反例，误差相对独立参考。正常程序在 TF 断链或外推失败时不给出坐标。验证范围是停稳后观察，未测试高速运动、滚动快门或跨时刻补偿。

**标定结论**。A 标称链核对 PASS，B 独立物理参考 PASS。已核验仿真标称外参，未独立求解手眼参数。C 分支 NOT RUN，已有有效安装关系且未发现可复现的超差，无需拟合候选参数。两幅静止姿态也不足以约束独立手眼求解。

## 4. 复现实验

### 构建和环境

从仓库根目录、系统 Python 的干净 Bash 执行。全量测试会创建自己的受控仿真实例，等其退出再做手动实验。

```bash
scripts/setup_env.sh
scripts/build.sh
scripts/test.sh
```

终端 A、B、C 都先执行下面的环境命令。113 是本次现场域，选择空闲非零域并在所有现场终端保持一致。回放要另用空闲域。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID=113 GZ_PARTITION=eos13_113
root=data/runs/task13
example=data/examples/task13
```

### 路径一 · 直接使用已保存的实测数据

无须启动 Gazebo。`query` 按文件名检查 frame_key，找不到时不会切换最新帧。第一条保留完整 5×5 结果，第二条为严格单像素，第三条预期以非零状态返回 MIXED_DEPTH。最后一条运行 18 点验证、20 mm 扰动、恢复和跨姿态对照。`results.json`、`points.png` 写入独立目录。

```bash
frame="$example/observe/aa5e0ebf7590-249534000000.npz"
mkdir -p "$root/recheck"
ros2 run embodied_perception camera query "$frame" 320 260 --image "$root/recheck/hit.png"
ros2 run embodied_perception camera query "$frame" 320 260 --radius 0
ros2 run embodied_perception camera query "$frame" 303 40
/usr/bin/python3 scripts/camera_evaluate.py "$frame" "$example"/zero/*.npz --out "$root/recheck"
```

有显示环境可打开同一张 RGB 图。左键点选，C 清空，Q 或 Esc 退出。显示原图像素，不缩放、不裁剪，信息栏在图像下方。鼠标查询与 CLI 都调用 `locate_pixel`。

```bash
ros2 run embodied_perception camera gui "$frame"
```

**RViz2**。在独立空域打开两个终端。A 使用下面的基座固定视图。B 在显示期间运行验证命令，30 秒后自动清除。也可以用 `query "$frame" 320 260 --markers 10` 查看单点。不同的标记发布程序共享清空操作，依次运行。

```bash
# A
rviz2 -d ros2_ws/src/embodied_bringup/config/camera.rviz
```

```bash
# B
/usr/bin/python3 scripts/camera_evaluate.py "$example"/observe/*.npz "$example"/zero/*.npz \
  --out "$root/recheck" --markers 30
```

![WSLg 下实测 RViz2。绿色测量点，橙环中心是独立参考，红箭头为误差的 20 倍](../data/examples/task13/rviz.png)

`/camera/measurements` 使用 visualization_msgs/MarkerArray。背景按行列每 6 个像素抽取同帧有效深度，反投影后用原始 RGB 着色，便于看清点对应的物理表面。背景与测量共享相机模型，不能作为独立参考。绿色是测量点，橙环中心为参考，红箭头从参考指向测量，放大 20 倍。离线无 TF 发布者时 RViz 可提示 Global Status Warn，固定帧与数据都是 `arm_base_link`，无需添加假 TF。历史标记保留拍摄时间，1 s 生命周期，展示期间刷新，清空或退出发送 DELETEALL。实时的 `odom` 视图若已超出 TF 缓存，改用此基座视图。

### 路径二 · 重新采集

**A 启动**。两条检查均空时再启动。标定布局限定 manipulation_lab、默认 640×480、控制器和传感器开启，与抓放、MoveIt 场景管理和回放互斥。无隐式授权和运动。等出现 `sensors ready` 和监控正常。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab calibration:=true
```

**B 只读核对，先保存零位**。创建新目录防止把不同批次的帧误配。后续 B 命令都在同一个终端执行。

```bash
ros2 topic echo /camera/camera_info sensor_msgs/msg/CameraInfo --once --qos-reliability best_effort
ros2 topic info /camera/image_raw -v
ros2 topic info /camera/depth/image_raw -v
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
mkdir -p "$root"
run=$(mktemp -d "$root/session-XXXXXXXX")
echo "$run"
/usr/bin/python3 scripts/camera_reference.py "$run/zero"
```

**C 独立切换观察姿态**。只有以下小节会请求实际运动。先确定是自己创建的独占仿真，控制器已就绪、底盘已停稳、启用状态为 false、当前处于零位。使用 Task 09 的受管接口。原路径的离线检查加入了标定靶的碰撞盒，每段 101 个采样点检查整机并包住手指行程。未开放任意姿态规划。

```bash
(
  set -e
  trap "ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'" EXIT
  ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
  ros2 run embodied_tools preset_client stowed
  ros2 run embodied_tools preset_client observe
)
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
```

两次都要看到 `success=True`、`stop_confirmed=True`，最后 `enabled=false`、`base_stopped=true`、`execution_state=IDLE`。初次直接请求观察位时保护器曾报 BASE_MOVING，中止后确认停稳。现场也出现过两条独立客户端命令之间撤权。若出现拒绝或提前停止，查当前状态与数据连续性，保留日志，不降低门槛或盲目续发。确认停止并退出 A 后，从干净世界重建。

**B 保存、比较、交互**。前两条是独立评测，后三条可在完全关闭评测的情况下使用。`freeze` 单独保存新帧，`gui` 启动后自动冻结首个合格帧。N 丢弃当前画面并等下一组完整数据，仅在实时订阅模式有效。切换时清除标记和旧窗口。按命令打印的路径可精确重查任意一次点击。

```bash
/usr/bin/python3 scripts/camera_reference.py "$run/observe"
/usr/bin/python3 scripts/camera_evaluate.py "$run"/observe/*.npz "$run"/zero/*.npz --out "$run/results"
ros2 run embodied_perception camera freeze --out "$run/single"
ros2 run embodied_perception camera query "$run"/single/*.npz 320 260
ros2 run embodied_perception camera gui --out "$run/clicks"
```

**B 录制与退出**。机械臂保持停稳且禁用，关闭交互窗口后执行。等录制端写完 MCAP 索引并退出，再在 A 用 Ctrl+C 关闭仿真。停止其他运行中的传感器、控制器与运动服务端。该次模拟的原始记录只放本机 `data/runs/task13`。

```bash
ros2 run embodied_bringup observation_bag record "$run/bag" --seconds 9
```

### E6 · 隔离回放

沿用 [Task 08 白名单](../ros2_ws/src/embodied_bringup/scripts/observation_bag.py)，只播放 11 个观测话题。回放命令直接使用录制的 `/clock`。不另加 `--clock`，也不启动 robot_state_publisher、仿真或控制系统。以下在仍保留 `run` 的 B 中执行。接收器提前运行，覆盖播放器发现等待期。

```bash
(
  set -e
  export ROS_DOMAIN_ID=114 GZ_PARTITION=eos13_replay_114
  test -z "$(ros2 node list --no-daemon --spin-time 2)$(gz topic -l)"
  ros2 run embodied_perception camera freeze --timeout 30 --out "$run/replay" &
  listener=$!
  ros2 run embodied_bringup observation_bag play --rate .5 "$run"/bag/embodied_*
  wait "$listener"
  ros2 run embodied_perception camera query "$run"/replay/*.npz 320 260
)
```

实测录制 `data/runs/task13/bag/embodied_20261231_094038_775459`。白名单对账包括 5877 条时钟、587 条关节、408 条动态 TF、1 条静态 TF、1 条机器人描述、294 条里程计、294 条 IMU、58 条扫描、RGB 与深度各 88 帧、89 条 CameraInfo。唯一时钟和晚加入静态 TF 均通过。回放 255.000 s 的静止帧与 249.534 s 的实测样本时间不同，RGB、深度和 K 数组逐元素相同，(320,260) 的定位差小于 10⁻⁹ m。最终版接收端在 255.000 s 冻结，丢弃 1 组。重新从该帧提取 18 个像素，逐点与观察位比较，最大距离 5.42×10⁻²⁰ m。对账、接收和对比日志分别为 `play_final.log`、`freeze_replay.log`、`compare.log`。回放观测与参考值分开保管，MCAP 不随仓库分发。

## 5. 排障

以下命令沿用第 4 节的环境变量。`frame` 指向仓库中的观察位快照。在线检查需在本次独占域执行。`tf2_echo` 仅用于判断当前链路是否连通，不能代替图像时间上的查询。

| 现象 | 第一条命令 | 关键字段 | 可能原因 | 复验方法 |
|---|---|---|---|---|
| 深度差一千倍 | `ros2 topic echo /camera/depth/image_raw --once --no-arr` | encoding、step | 将米再次乘 0.001，或把毫米当米 | 对零位青色面检查 Z≈0.590 m |
| 左右或上下颠倒 | `ros2 run embodied_perception camera query "$frame" 330 260` | uv、camera、T_B_C | 行列互换或重复做光学旋转 | 复查 E1 三点，向右 X_C 增、Y_B 减 |
| 整体固定偏移 | `ros2 run tf2_ros tf2_echo tool0 wrist_optical_frame` | Translation、Rotation | 错用外壳原点或装配偏移 | 核对法兰局部 Z=95 mm，再比较 E4 三组带符号均值 |
| 边缘误差增大 | `ros2 topic echo /camera/camera_info --once --qos-reliability best_effort` | K、P、D、ROI、尺寸 | 主点或缩放不匹配 | 恢复原生图后比较 groups.center 和 groups.edge |
| 前景点跳到背景 | `ros2 run embodied_perception camera query "$frame" 303 40` | rect、fraction、max_residual_m | 取样跨面、中心空洞或配准不符 | E2 中间应拒绝，两侧深度不同 |
| 换姿态后漂移 | `ros2 run embodied_perception camera query "$frame" 320 40` | stamps_ns、T_B_C、chain | 沿用了旧的法兰位姿 | 比较 E5 的 repeat_mm 与 wrong_time_mm |
| 旧帧点击错位 | `ros2 run embodied_perception camera query "$frame" 320 260` | frame_key、history、uv | 点选时读了新深度或用了窗口坐标 | 用刚打印的路径查同个像素，比较两份 JSON |
| TF 提示外推失败 | `ros2 topic info /tf -v` | 发布者、QoS、TF_UNAVAILABLE | 动态关节尚未覆盖采集时刻或时间源冲突 | 确认单时钟，再 freeze 新帧，禁止改用最新 TF |
| 回放缺少静态边 | `ros2 topic info /tf_static -v` | rosbag2_player、Transient Local | 漏录静态消息或回放订阅持久性不匹配 | 用 ros2 bag info 核对记录，按 E6 先起监听器 |

如果输入没有配对，先看 `dropped` 与错误码。`TIME_MISMATCH` 表示时间戳没有合成一组，`STALE_FRAME` 表示超过年龄限制，`CLOCK_PAUSED` 表示时钟停止推进。`TF_SOURCE_CONFLICT` 和 `UNREGISTERED_SOURCE` 要先排除混入第二套系统。`FRAME_KEY_MISMATCH` 表示文件名与内容不一致。重新采集时创建新会话，保留有问题的原件用于排查。

## 6. 实验证据与验收

[结果 JSON](../data/examples/task13/results.json) 的标定标识为 `da5e910ca20dcdd9`。标识来自相机模式 `harmonic-wrist-rgbd-640x480-v1` 和 K。每次拍摄的动态外参另存于 NPZ 的 `bc`。与 NPZ 同名的 `.ref.json` 单独保存物理参考、基座与标定板世界位姿和参考采样时间。下载快照后请保留文件名。

路径缩写 `$example` 和 `$root` 见第 4 节。前者随源码保留，后者是本机忽略目录。以下简写均对应上面的完整命令。

- **Q** 用 `ros2 run embodied_perception camera query "$frame" 320 260` 复算一帧。
- **V** 用 `/usr/bin/python3 scripts/camera_evaluate.py "$frame" "$example"/zero/*.npz --out "$root/recheck"` 复算 E1～E5。加 `--markers 30` 查看标记。
- **T** 用 `/usr/bin/python3 -m pytest -q ros2_ws/src/embodied_perception/test` 检查合成输入和异常路径。在已加载安装空间的终端执行。
- **L** 依次执行第 4 节路径二的启动、话题检查与 `camera_reference.py`。**R** 执行 E6 子 Shell 内的接收与白名单回放。

| 实验 | 状态 | 复验与证据 |
|---|---|---|
| E1 | PASS | Q、V，examples 中同一平面三个像素，[点选图](../data/examples/task13/selected.png) |
| E2 | PASS | V，edges、edge_test 和 [边界图](../data/examples/task13/points.png) |
| E3 | PASS | V，nominal.rows、groups，18/18，另见 [RViz](../data/examples/task13/rviz.png) |
| E4 | PASS | V，shifted.rows 的 change_mm，restored 与 nominal 完全一致 |
| E5 | PASS | L、V，zero.rows 及 `$root/move4` 的两次停止确认 |
| E6 | PASS | T 的异常注入与 R 的真实回放分开执行，见 `$root/replay.log`、`$root/replay` |

| 编号 | 状态 | 复验与证据 |
|---|---|---|
| A01 | PASS | L，`$root/board`、`$root/observe/*.sdf`，第 1 节安装链 |
| A02 | PASS | Q、T，K、test_model 和 test_frozen，限原生图 |
| A03 | PASS | V 的 zero.rows 对照 Z 和 ray_m，T 的 test_decode、test_depth |
| A04 | PASS | V 的 aligned、edges，T 的 test_source_conflict，未知配置拒绝 |
| A05 | PASS | L 的 freeze，T 的 test_pairing、test_timed_tf，严格同戳 |
| A06 | PASS | Q、T 的 test_math 和第 2 节手算 |
| A07 | PASS | Q、camera gui、V 加 --markers，`$root/gui_final.log`、`$root/repeat.log`、`$root/livegui.png` 和 RViz 截图 |
| A08 | PASS | L、V 的 nominal.summary 与两份独立参考文件 |
| A09 | PASS | V，第 3 节误差预算与 nominal.rows，限表面点 |
| A10 | PASS | V，shifted.summary 超差，restored.summary 通过 |
| A11 | PASS | L、V，法兰固定边与 zero.rows 两个实测姿态，C 分支 NOT RUN |
| A12 | PASS | T，帧时间、校验、无效输入、TF 和标记清理测试 |
| A13 | PASS | 独立执行 freeze、Q，`$root/no_ref` 只有快照，无真值文件 |
| A14 | PASS | R，`$root/record.log`、`$root/replay.log` 和第 4 节消息对账 |
| A15 | PASS | `scripts/test.sh` 中传感器、控制、机械臂和 pick 测试，`$root/regression.log`。另跑 `python3 scripts/pick_bench.py preview` 得到 PREVIEW、moving=False，见 `$root/preview.log` |
| A16 | PASS | Q、V、T、L、R，第 1～7 节以及 `$example` 中的实测文件 |

### 本机复测记录

- 相关基线通过 19 项。首次全量测试进程在控制测试期间收到终止信号，按中断处理。完整重跑 `scripts/test.sh` 成功，9 包 157 项，另 4 项跨语言通信测试通过。随后补充异常、显示及时间边界测试，再执行环境检查和 9 包构建，在 `ros2_ws` 下运行 `colcon test --packages-select embodied_perception --return-code-on-test-failure` 和 `colcon test-result --verbose`。最终相机包 17 项通过，累计工作区 162 项，零失败、零跳过。见 `$root/setup_end.log`、`$root/build_end.log`、`$root/regression.log` 和 `$root/perception.log`。未运行远端 CI。
- 现场启动、话题和状态复查见 `$root/live_check.log`、`$root/final_info.log`、`$root/final_state.log`。新零位快照 `$root/zero_final` 的三块高靶 RMSE 仍为 0.887 mm。传感器订阅时未开启评测，机器人停稳、禁用且 IDLE。
- 本机 WSLg 的 OpenCV 实际窗口由 Qt 测试事件点选。离线观察位 (320,260) 的完整回传与 Q 相同。实时窗口在 52.934 s 冻结，点选 (320,440) 得到 Z=0.590 m，B 中约 (0.900,0,0.232102) m。清除后按 N 重新冻结 54.400 s 的帧，Q 退出。首帧与另起进程重读输出一致，见 `$root/repeat_query.json`。RViz2 的实际窗口和标记过期后清屏截图见 `$root/rviz_surface.png` 与 `$root/cleared_final.png`。

## 7. 留给 Task 14 的输入

标记提取和物理参考都留在评测脚本中。目标检测器可以在同一张 `frame.rgb` 上确定列 u、行 v，随后查询可见表面。以下例子不需要 Gazebo。

```python
from pathlib import Path
from embodied_perception.geometry import Frame, locate_pixel

frame = Frame.load(next(Path('data/examples/task13/observe').glob('*.npz')))
hit = locate_pixel(frame, 320, 260, 'arm_base_link')
if hit['ok']:
    print(hit['frame_key'], hit['base'], hit['unit'], hit['fraction'])
else:
    print(hit['reason'])
```

在线首次接入可用 `Reader(node).capture(timeout=15.)`。该方法自己 spin，适合独立的单线程采集程序。已有执行器时保留一个 Reader，在定时回调中调用非阻塞的 `read()`，未就绪返回 None，数据有误会抛出 ValueError。实时使用 `locate_pixel(..., now_ns=...)` 时传当前仿真纳秒，先确认时钟在推进且会话没有变化。省略时一律是历史测量。定位失败不能取上次坐标顶替。

精读顺序为 [Reader.feed、Pairs.ready、Reader.read 和 lookup](../ros2_ws/src/embodied_perception/embodied_perception/frames.py)，[camera_model、depth_meters、sample、unproject 和 locate_pixel](../ros2_ws/src/embodied_perception/embodied_perception/geometry.py)，最后对照 [gui](../ros2_ws/src/embodied_perception/embodied_perception/camera.py) 与 [markers](../ros2_ws/src/embodied_perception/embodied_perception/display.py)。目标中心建模、抓取方向和 TCP 规划均在本接口之外。没有验证侧桌、被遮挡面、运动中的目标、其他相机内参或真实硬件。
