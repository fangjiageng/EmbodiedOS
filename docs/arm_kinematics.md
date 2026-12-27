# Task 09 · 从六个关节到两指之间

把机械臂停在工作台前。屏幕里的 `grasp_frame` 是模型给出的固定工具中心点（TCP），实际夹持中心则在左右指垫内表面之间。两指运动不同步时，这两个位置能差多少？本次仿真开爪途中测得约 **0.213 mm**。下面先复现实验，再用坐标链和 Gazebo 的物理 Link 核对结果。

![RViz2 实拍，观察位可见腕部 RGB-D、法兰、双指和抓取中心](arm_observe.png)

图中坐标轴来自 TF，红、绿、蓝分别是局部 X、Y、Z。图示为观察位开口 70 mm。夹爪闭合时三组轴会重合，打开后可见 TCP 留在中间。物理采样仅输出数表，无第二组 TF 或物理标记。

## 从干净终端开始

本实验只适用于独占的本机 Gazebo。使用 Ubuntu 24.04、Jazzy 和系统 Python，在仓库根目录执行。缺依赖时按[开发指南](development.md)处理。先做离线检查，完整回归会自己启动仿真，应与手动实验错开。

```bash
scripts/setup_env.sh
scripts/build.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
/usr/bin/python3 -m pytest -q -s ros2_ws/src/embodied_bringup/test/test_arm_geometry.py
```

终端 A、B、C **都执行**下段。A 运行仿真，B 提交请求，C 只读观察或撤销许可。启动前在 A 检查域和分区，若有其他机器人、节点或世界，请先换一对空闲的值并同步三个终端。不要连接真机、运行回放、键盘、控制演示或直接调用底层控制器。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=135 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=eos09_135_kin
```

先在 A 验证空场。默认受控、传感器开启、许可关闭，启动不会回零或开爪。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=empty_world arm_lab:=true
```

等 `sensors ready`、监控正常和控制器就绪。B 核对来源，首轮及每次重启都要做。`/clock` 和 `/joint_states` 各有一个发布者。四个控制器均应 active，硬件仅有本仿真的 `EmbodiedBotSim`。状态应为 `enabled=false`、`IDLE`、`DISABLED`、`base_stopped=true` 和 `controllers_ready=true`。不满足就停止在只读步骤。

```bash
ros2 topic info /joint_states -v
ros2 topic info /clock -v
ros2 control list_hardware_components
ros2 control list_controllers
ros2 action list -t
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
ros2 run embodied_tools arm_state
ros2 run embodied_tools arm_state --reference base_footprint
```

C 连续观测，Ctrl+C 只退出查询。默认参考系为 `arm_base_link`，换为 `base_link` 后零位 TCP 应从 (0.3875, 0, 0.350) m 变成 (0.3275, 0, 0.410) m。

```bash
ros2 run embodied_tools arm_state --reference base_link --watch
```

B 逐行执行。启用成功后再发第一个请求。每步都等 `status=4`、`success=True` 和 `stop_confirmed=True` 并看实际位置。任何拒绝或错误都先检查状态，禁止自动重试。

```bash
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools arm_state
ros2 run embodied_tools preset_client observe
ros2 run embodied_tools arm_state
ros2 run embodied_tools preset_client pre_grasp
ros2 run embodied_tools arm_state
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools arm_state
```

保持收纳，按下文实验 2 开合，取消和禁用实验只在空场做。退出每个场景前，B 撤销许可，确认 `IDLE`、停止、无任务。C 停止查询，先关 RViz 窗口。若提示保存本次自动生成的临时 `robot.rviz`，选择 Discard。等 RViz 进程退出，再在 A 按 Ctrl+C，等所有子进程退出。

```bash
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
```

空场通过后，在 A 启动工作台，重复上面的只读核对、启用、预设往返、开合与退出。桌边不要使用旧的 `ready` 或移动底盘。WSL 图形负载高时可附加 `resolution:=320x240`，自动化图像验收使用默认 640×480。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab arm_lab:=true use_rviz:=true
```

## 关节、法兰和夹持截面

用 B 表示机械臂安装面，F 表示法兰，C 表示固定 TCP。长度用 m、角度用 rad。所有变换采用右手系，`T_A_B` 左乘 B 系的齐次点得到 A 系的点。下图的平移量用父坐标系表示。

```text
odom → base_footprint → base_link (+0.095 Z)
                         ├─ camera_link → camera_optical_frame
                         └─ arm_base_link B (-0.06 X, +0.06 Z)
                             → arm_link_1 → 2 → 3 → 4 → 5 → arm_link_6
                             → tool0 F (+0.035 X)
                                ├─ wrist_optical_frame (可选)
                                └─ gripper_link
                                    ├─ left_finger_link  → left_pad
                                    ├─ right_finger_link → right_pad
                                    └─ grasp_frame C (+0.0775 X)
```

下表按 `arm_controller` 的顺序。轴在各自关节局部坐标系中表达，零位为模型定义的 0。来源为 [arm.xacro](../ros2_ws/src/embodied_description/urdf/arm.xacro) 和 [controllers.yaml](../ros2_ws/src/embodied_control/config/controllers.yaml)。

|序号及关节|父 → 子|类型|轴|零位|范围 rad|速度上限 rad/s|
|---|---|---|---|---:|---:|---:|
|1 arm_joint_1|arm_base_link → arm_link_1|revolute|+Z|0|±π|1.5|
|2 arm_joint_2|arm_link_1 → arm_link_2|revolute|+Y|0|±π/2|1.2|
|3 arm_joint_3|arm_link_2 → arm_link_3|revolute|+Y|0|±2.2|1.2|
|4 arm_joint_4|arm_link_3 → arm_link_4|revolute|+X|0|±π|1.5|
|5 arm_joint_5|arm_link_4 → arm_link_5|revolute|+Y|0|±π/2|1.5|
|6 arm_joint_6|arm_link_5 → arm_link_6|revolute|+X|0|±π|2.0|

|实际帧|用途|
|---|---|
|`base_footprint`、`base_link`|地面投影、底盘本体|
|`arm_base_link`|机械臂基座，默认查询原点|
|`arm_link_6`、`tool0`|末节刚体和法兰，两者同向，原点相差 35 mm|
|`gripper_link`|与法兰重合的掌部安装座|
|`left_pad`、`right_pad`|实验模式下两指碰撞盒的内表面中心|
|`grasp_frame`|已有固定 TCP，沿 +X 接近，+Y 指向左指，+Z 由右手系确定|
|`camera_optical_frame`、`wrist_optical_frame`|默认底盘视角、实验腕部视角，光学轴 X 右、Y 下、Z 前|

[夹爪模型](../ros2_ws/src/embodied_description/urdf/gripper.xacro)中掌长 40 mm，手指碰撞盒 75×12×26 mm。局部指垫点分别为 (37.5, −6, 0) 和 (37.5, +6, 0) mm。选在距指尖 37.5 mm 的截面，因此 `p_F_C=(40+37.5,0,0)` mm。新增帧只有固定关节，测试逐项比较两种模式下的惯量、碰撞和控制配置。唯一的模型 TF 发布者是现有的 `robot_state_publisher`。

## 实验 1 · 只转腕部，为什么 TCP 有时不动

在已加载环境的终端离线执行。保持前四轴为 0，分别单独改变第六、第五轴。此实验只读展开的 URDF，避免给控制器发送任意关节数组。

```bash
/usr/bin/python3 -m pytest -q -s ros2_ws/src/embodied_bringup/test/test_arm_geometry.py::test_wrist_offset
```

[Model.pose](../ros2_ws/src/embodied_tools/embodied_tools/kinematics.py) 从目标帧沿父关节回溯。每级变换都是固定安装位姿乘以绕局部轴的旋转或沿轴的平移，固定关节只保留安装位姿。旋转使用 SciPy。对实测关节向量 q，有

```text
T_B_C(q) = T_B_F(q) @ T_F_C
p_B_C(q) = p_B_F(q) + R_B_F(q) @ p_F_C
```

`p_F_C` 是从法兰指向 TCP、用法兰轴表示的向量。必须先转到 B 系才能相加。零位 F 的 x 为 0.150 + 0.075 + 0.050 + 0.035 = 0.310 m，z 为 0.050 + 0.100 + 0.200 = 0.350 m。第六轴滚转时工具沿旋转轴伸出，轴上的点不动。第五轴俯仰时 F 和 C 绕同一中心走不同半径的圆弧，半径分别为 0.085 和 0.1625 m。

|q₅, q₆ (rad)|F 在 B 中 (m)|旋转后的偏移 (m)|C 在 B 中 (m)|
|---|---|---|---|
|0, 0|(0.310, 0, 0.350)|(0.0775, 0, 0)|(0.3875, 0, 0.350)|
|0, 0.4|(0.310, 0, 0.350)|(0.0775, 0, 0)|(0.3875, 0, 0.350)|
|0.61, 0|(0.294670, 0, 0.301306)|(0.063523, 0, −0.044397)|(0.358193, 0, 0.256909)|

最后一行正是 `observe`。工具方向为绕 Y 转 0.61 rad，四元数 xyzw 约 (0, 0.300293, 0, 0.953847)。在 B 系直接加 0.0775 m 到 x 会漏掉约 44.4 mm 的下降。

## 实验 2 · 固定机械臂，看两指和中点

在 B 已启用、机械臂收纳且空载时逐行执行。C 用 `arm_state --watch` 对照 `width_mm` 和 `center_shift_mm`，也可用 `ros2 topic echo /joint_states --once` 按名称找出两指。每次稳定后再发下一条。

```bash
ros2 run embodied_tools gripper_client 0.06
ros2 run embodied_tools gripper_client 0.03
ros2 run embodied_tools gripper_client 0
ros2 run embodied_tools gripper_client 0.06
```

两指都是 0～40 mm 的移动关节，左指沿 +Y，右指沿 −Y。零位时两关节原点相距 12 mm，减去各自 6 mm 半厚度后净间隙为 0。令两关节读数为 L、R，均以朝外为正。以 F 为参考，内表面的 y 为 +L 和 −R，实际净开口 `w=L+R`，中点相对固定 TCP 的有符号偏移为 `(L−R)/2`，命令行报告其绝对值。需要在基座中表示实际中心时，将此偏移沿 TCP 的局部 Y 轴旋转后加到固定 TCP 上。

模型 mimic 倍率 1、偏置 0，理想情况下 R=L。主动关节外移 1 mm 时总开口增加 2 mm。申请 60 mm 要给左指 0.030 m。控制器只命令 `left_finger_joint`，最大净开口 0.080 m，单指每步最多 2 mm。DART 对物理 mimic 的支持有限，受控仿真由插件联动。测量始终使用两指实值。

|目标 mm|理想左右指垫 y mm|稳定帧数|末帧物理开口 mm|关节与物理开口差均值 / 最大 mm|
|---:|---:|---:|---:|---:|
|60|+30 / −30|49|59.9988|0.001200 / 0.001200|
|30|+15 / −15|53|30.0014|0.001439 / 0.001439|
|0|0 / 0|52|0.0014|0.001439 / 0.001439|
|60|+30 / −30|47|59.9993|0.000663 / 0.000663|

首次开爪的 161 个运动样本中，开口差均值 0.102 mm、峰值 0.510 mm，关节推得的中点偏移峰值 0.213 mm。停稳后偏移低于 0.001 mm。开口达到目标只说明空载行程完成。

## 实验 3 · 注入 10 mm 并用第三条路径校验

重跑实验 1，查看 `bias_mm`。测试仅复制计算结果，在局部 +X 增加 0.010 m。零位和滚转时基座系差值 (10, 0, 0) mm，俯仰后为 (8.196, 0, −5.729) mm。两者模长均为 10 mm。下方集成测试还将每个静态样本的副本与 Gazebo 对比，要求注入后误差超过 5 mm，不修改模型、在线关节或 TF。

|路径|输入与方法|能检查什么|
|---|---|---|
|A|`/robot_description` 与单条 `/joint_states`，按名称取六轴和双指做 FK|关节顺序、安装和工具偏移、净开口|
|B|在该关节源时间戳查询 tf2 的 `arm_base_link → grasp_frame`|链路、映射与时间一致性。与 A 共享模型及关节|
|C|Gazebo `/world/manipulation_lab/pose/info` 或 `/world/empty_world/pose/info`，配合 `gz sdf -p` 的合并后碰撞几何|物理 Link 的位置、方向、开口。局部尺寸与模型同源，无法检出所有共同建模偏差|

A 的只读工具从 transient local 的机器人描述建链。要求单一关节发布者，一帧内数据齐全，拒绝重复名、数组不齐、非有限、越界、拆包、旧戳和超过 50 ms 的未来戳。源龄及接收后单调时间上限均为 250 ms，端点数值容差 10⁻⁵ rad 或 m。初次等待至多 8 s，连续模式约 2 Hz。时钟回退丢弃快照和动态 TF。B 最多等 120 ms，允许按源戳插值，不回退到最新 TF。`FK=valid TF=unavailable` 可用下列只读重映射复现，预期退出码 2。普通查询的 `physical=unavailable` 表示未接入测试专用的 C。

```bash
ros2 run embodied_tools arm_state --ros-args -r /tf:=/task09/absent
```

[Trial.measure](../ros2_ws/src/embodied_bringup/test/test_arm_lab.py) 读取模型世界位姿 M 和同帧内部 Link 相对位姿。固定关节合并后，基座由底盘上的立柱碰撞圆柱中心减半高恢复。对每侧指垫，用 `P_world = M @ T_model_finger @ P_local`，再左乘该帧 `T_world_B` 的逆。两点均值给出中心。方向取 `arm_link_6` 的实际刚体旋转，开口取左右点之差在其 +Y 上的投影，闭合时也无需归一化近零向量。C 独立于 TCP 的 TF 和法兰到 TCP 偏移。

位置差取欧氏距离。单位四元数角差为 `2 acos(min(1, |q₁·q₂|))`，q 与 −q 等价。A、B 源戳一致。C 选最近帧，限 10 ms，即一个 100 Hz 关节周期。静态门限在采样前按任务给出的排查值固定为 5 mm、1°、3 mm，位置小于半指厚，开口沿用 Task 05 的物理检查。运动中有插值和不同步，单列统计。

### 工作台实测

下表用 B 系。`t` 是末帧仿真秒，`Δq` 是该帧六轴绝对误差最大值。各误差栏均为 **均值 / 最大值**，角度单位 °，位置单位 mm。静态每段等待任务确认停止后再采 60 帧，至少要求 20 帧有效。三姿态闭合时物理开口约 0.000021 mm，A 与 C 的开口差均低于 10⁻¹² mm。这是理想仿真下的数值一致性，不能外推为真机精度。

|静态 t|有效帧|Δq rad|A-B mm|A-B °|A-C mm|A-C °|C 最大时差 ms|丢弃 同步/TF|
|---|---:|---:|---|---|---|---|---:|---|
|stowed 11.090|49|8.98e−12|4.12e−10 / 6.45e−9|0 / 0|0.001332 / 0.001332|8.69e−5 / 8.69e−5|9|8 / 3|
|observe 15.000|47|6.82e−12|7.48e−11 / 2.55e−9|0 / 0|0.000865 / 0.000865|1.54e−5 / 1.56e−5|8|10 / 3|
|pre_grasp 20.450|49|1.72e−11|3.86e−13 / 6.00e−12|0 / 0|0.001802 / 0.001802|1.85e−5 / 1.85e−5|6|9 / 2|
|收回 27.210|48|8.98e−12|2.08e−13 / 5.72e−13|0 / 0|0.000838 / 0.000838|2.67e−5 / 2.67e−5|6|8 / 4|

|运动至|有效帧|A-B mm|A-B °|A-C mm|A-C °|剔除静止帧|
|---|---:|---|---|---|---|---:|
|stowed|174|0.032 / 0.083|0.0044 / 0.0105|0.306 / 1.272|0.0426 / 0.1747|44|
|observe|201|0.021 / 0.071|0.0098 / 0.0292|0.223 / 0.994|0.1074 / 0.4294|128|
|pre_grasp|337|0.009 / 0.061|0.0002 / 0.0015|0.140 / 0.648|0.0023 / 0.0089|129|
|经 observe 收回|539|0.014 / 0.165|0.0040 / 0.0658|0.133 / 0.658|0.0304 / 0.2981|47|

这轮四段运动的 C 时差最大 9 ms，没有因同步或 TF 丢帧。所有轴速度绝对值均小于 0.001 rad/s 或 m/s 的帧从运动统计剔除。静态和动态都按每个物理帧消除基座运动，另外相对起点检查模型平移，工作台记录的峰值为 0 mm，验收要求低于 5 mm。

## 桌面和可走的关节路径

两个场景均以世界坐标 (0, 0, 0.003) m、yaw=0 出生。落地后按名义安装尺寸，B 在世界 (−0.06, 0, 0.155) m。[工作台](../ros2_ws/src/embodied_simulation/worlds/manipulation_lab.sdf) 相对 B 的 x 范围 [0.44, 0.98] m，y 范围 [−0.55, 0.55] m，台面 z=0.165 m。方块边长 60 mm，中心 xy=(0.54, 0.10) m，落稳后顶面 z=0.225 m。圆柱半径 35 mm、高 100 mm，中心 xy=(0.57, −0.12) m，顶面 z=0.265 m。

[预设与路由](../ros2_ws/src/embodied_tools/embodied_tools/preset.py) 复用 Task 05 的收纳角和静止端点五次轨迹。按零位 → stowed → observe → pre_grasp 走，收回经过 observe。旧 ready 只在空场走 stowed 分支。每段时长至少 0.8 s，且不小于各轴位移除以限速的最大值乘 2.5。五次插值峰速为平均速度的 1.875 倍。取消后，仅允许从路径附近逐轴误差 0.03 rad 以内的位形重新请求。

|到达姿态|六轴 rad|TCP 在 B 系的 xyz mm|从上一行或零位出发的环境 / 自身分离下界 mm|
|---|---|---|---|
|stowed|0, −0.55, 0.82, 0, −0.58, 0|267.065, 0, 310.062|87.0 / 32.46|
|observe|0, 0, 0, 0, 0.61, 0|358.193, 0, 256.909|82.20 / 31.67|
|pre_grasp|0, 0.95, −1.63, 0, 1.25, 0|474.446, 0, 320.125|33.0 / 19.63|

[离线检查](../ros2_ws/src/embodied_bringup/test/test_arm_geometry.py) 每条名义线段取 101 点，对碰撞盒、圆柱外包盒做分离轴投影。手指覆盖 0～80 mm 整个开合范围，检查非相邻连杆、底盘、底盘相机和环境，物体包住出生到落稳的高度。离散要求分离超过 5 mm，最紧处分别是右指与圆柱、第四和第六连杆。它不能证明连续轨迹、起点容差内所有偏差、其他世界或任意目标无碰撞。

预抓取对准台面前缘两物之间的空区，未对准方块中心。此时工具向下俯仰 0.57 rad，最低指尖比 TCP 低 `37.5 sin(0.57) + 13 cos(0.57) ≈ 31.18` mm。示例再留 20 mm 裕量，B 系建议 TCP 最低高度为下方表面高度加 51.18 mm，台面、方块、圆柱分别为 216.18、276.18、316.18 mm。实际 320.125 mm 只验证了到达和收回，未执行下降。

**观察位的相机选择。** 默认底盘相机低于桌面，实测像素 (320,50) 看见棕色桌板，深度 0.4358 m。转腕无法改变固定相机视角。因此 `arm_lab:=true` 将同一个仿真 RGB-D 源移到法兰局部 +Z 95 mm，沿 +X 看，保留原外壳和默认模式，沿用 [Task 08 话题与检查](sensors.md)。这是虚拟视角，未加入真实相机质量或做标定。观察位 640×480 同戳图像中，方块顶面中心投影到 (94,278)，RGB8=(219,127,70)，32FC1 光轴深度 0.244797 m，几何预期 0.244798 m。检查 11×11 邻域的深度中位数偏差小于 15 mm，并将 sRGB 解码至线性光强后比较红绿通道。该区域未被手指遮住。

## 实验 4 · 取消和禁用后怎样证明停稳

只在空场执行。准备好已启用的 stowed 与 60 mm 开口。B 请求观察位，收到 MOVING 后按单调时间延迟 0.5 s 再取消本次目标。等 `status=5`、`stop_confirmed=True`、状态恢复到 `IDLE / DISABLED` 才逐条重新启用并收纳。再从 60 mm 向 0 运动并取消。

```bash
ros2 run embodied_tools preset_client observe --cancel-after 0.5
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client stowed
ros2 run embodied_tools gripper_client 0 --cancel-after 0.01
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
```

确认夹爪取消有停止证据后，再改用撤销许可。C 提前输入下一段的第一行，B 重新启用并启动观察动作。若动作先结束，本轮不能算中途禁用。

```bash
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}'
ros2 run embodied_tools preset_client observe
```

B 显示 MOVING 时，C 立即执行。比对 A 的同一上游 UUID、下游应答和终态，以及 B 的最终结果。恢复后需重新启用才可收纳。

```bash
ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
```

本机空场自动化集成按真实速度触发中断，要求第二轴超过 0.15 rad/s 或左指超过 0.01 m/s 且目标仍在途。手动命令按收到 MOVING 后的延时取消，两种方式的停止位置可能不同。下表为自动化结果，单位为单调毫秒。上层应答与最终结果从客户端发出请求计时，下游两列从服务器锁存中断原因计时，轮询可能在同一周期读到两个结果。稳定窗口按独立的仿真时间计。

|在途请求|上层应答|下游接受取消|下游终态 5|稳定窗口 s|客户端收到确认停止|上层终态|
|---|---:|---:|---:|---:|---:|---|
|取消 observe|2.30|43.1|68.2|0.280|370.75|5 CANCELED|
|取消闭合|2.09|45.8|46.4|0.280|398.32|5 CANCELED，停在 56.960 mm|
|撤销 observe 许可|2.39|46.6|47.1|0.280|374.37|6 ABORTED，DISABLED|

三次均为 `success=False`、`stop_confirmed=True`。`SetBool` 成功只表示许可变更已受理。服务端在下游终态后重新累计独立反馈，暂停时相同时间戳无法推进窗口。超过 3 单调秒仍无法证明停止会返回 `STOP_UNCONFIRMED` 并保留执行槽。迟到的句柄只取消原 UUID，旧目标已结束且新样本证明稳定后才释放，恢复数据不会续动。

### 取消时机的限制

在额外的空场命令行测试中，关闭传感器并把实时因子设为 0.35。夹爪从 60 mm 闭合，在 MOVING 后 0.3 秒取消。控制器 47 ms 后接受请求，开口停在 52 mm，但下游长时间保持状态 3（CANCELING）。3 秒时上层返回 `STOP_UNCONFIRMED`，继续锁定。直到关闭该实例才收到状态 5，耗时 28.772 秒，无法再取得终态后的新反馈。这次停止确认失败。不要通过加长等待、重复发令或强行解锁把它计为成功。

重启独立仿真后，在相同实时因子下，从约 24.949 mm 闭合，使用上面的 0.01 秒早期取消，实测 48.3 ms 接受、73.5 ms 进入终态 5、稳定 0.250 仿真秒，停在 23.131 mm。另一轮两个独立 CLI 进程实测 observe 执行时宽度请求被 BUSY 拒绝，撤销许可后机械臂稳定 0.260 仿真秒。早期取消仍受调度和单步进度影响。若迟迟无法证实停止，保持禁用，记录下游 UUID，检查下列状态并退出自己的隔离仿真。

```bash
ros2 topic echo /gripper_controller/gripper_cmd/_action/status --once
ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'
```

## 读写边界与排障

|操作|复用位置和数据契约|
|---|---|
|读关节、TCP、开口|`Reader.read_arm_state` 保留时间戳，`Model.read` 返回位姿、净开口和中点偏移，`Reader.report` 查询 tf2。只读不占执行槽|
|状态、许可|沿用 `/robot/state`、`/robot/get_status`、`/robot/set_enabled`，复用 Task 06 观测及健康汇总|
|机械臂|`/robot/move_to_preset` 使用 `embodied_interfaces/action/MoveToPreset`，下游 `/arm_controller/follow_joint_trajectory` 使用 `control_msgs/action/FollowJointTrajectory`，位置 rad|
|夹爪|`/robot/set_gripper_width` 使用 [SetGripperWidth](../ros2_ws/src/embodied_interfaces/action/SetGripperWidth.action)，目标、反馈和结果为净开口 m，失效读数 NaN。下游 `/gripper_controller/gripper_cmd` 使用 `control_msgs/action/ParallelGripperCommand`，只收单指位置 m，缺少上层中断原因及独立停止确认，因此增加薄适配|
|互斥与取消|`RobotApi.reserve` 在异步等待前保留唯一任务。`PresetTask.step` 和 `WidthTask` 共用清理状态机。客户端保留本次句柄，服务端按子目标 UUID 取消。冲突直接拒绝，不排队。Task 05 客户端用本机锁互斥，直接调用原生 Action 或发布底盘速度可绕过许可|

接单、实际发令和执行时检查许可、任务、仿真身份、健康、控制器和新鲜反馈。底盘连续 0.5 仿真秒线速 <0.02 m/s、角速 <0.05 rad/s、四轮各 ≤0.1 rad/s。桌边还要求里程计 xy 模长 <5 mm、姿态四元数 |z|<0.005。执行后稳定至少 0.25 仿真秒，独立样本间隔 ≤0.16 s。机械臂各轴 ≤0.05 rad/s，成功还需误差 ≤0.03 rad。夹爪各指 ≤1 mm/s、两关节差 <1.5 mm，成功还需总开口误差 ≤1 mm。接单、执行、停止超时分别 2、20、3 单调秒。反馈过期、堵转和中断都会阻止下一步。

|现象|检查命令|可能原因|复验方式|
|---|---|---|---|
|找不到包或入口|`ros2 pkg prefix embodied_tools`|终端加载了旧安装|重新构建并加载两层 setup，执行 `ros2 run embodied_tools arm_state`|
|FK 无效|`ros2 topic info /joint_states -v`、`ros2 topic echo /clock --once`|重复、缺关节、暂停或过期|确认单源、时钟推进且 `age_s` 合格|
|仅 TF 不可用|`ros2 run tf2_ros tf2_echo arm_base_link grasp_frame`|动态链断开或 TF 落后|去掉重映射，复验查询 `dt_s=0`|
|看不到方块|`ros2 topic echo /camera/image_raw --field header --once`|仍在底盘视角或未到观察位|确认 `wrist_optical_frame` 并复验 observe|
|拒绝或失去许可|`ros2 service call /robot/get_status embodied_interfaces/srv/GetRobotStatus '{}'`|BUSY、未停稳、重载导致反馈断档或身份不符|先检查日志、空闲和控制器，降图像分辨率，稳定后显式启用|
|停止未确认|`ros2 topic echo /robot/state --once`|旧目标无终态或速度样本不足|保持禁用，恢复观测并确认旧任务结束。受控整场重置后按启动步骤重建|
|退出时 Gazebo 或 RViz 超时|`ros2 node list --no-daemon`、`gz topic -l`|图形负载或多实例并行|逐个退出，先关窗口，再停 launch，确认本域清空再单独复测|

### 图形负载下复验

同时运行多组测试和窗口时，本机曾出现 `BASE_MOVING` 和 `DATA_STALE`。停车窗口中断也会触发前者，不能单凭该代码推断车轮发生位移。先退出其他测试，保持禁用并复查实际速度。若工作台仍丢帧，可在确认只连接本次工作台仿真后执行下段，降低仿真速度。曾在该设置下完成观察与开爪并取得上图。整场重启后恢复默认速率，单调时间超时始终不变。

```bash
gz service -s /world/manipulation_lab/set_physics --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 4000 --req 'real_time_factor: 0.45, max_step_size: 0.001'
```

## 基线与回归

本机 Ubuntu 24.04.4 WSL2，Python 3.12.3，Jazzy，rclpy 7.1.13，Gazebo Harmonic Sim 8.15.0，gz_ros2_control 1.2.20，ros_gz_bridge 1.0.25，controller_manager 4.50.0，joint_trajectory_controller 和 parallel_gripper_controller 4.43.1。原七包基线 103 项及 4 项跨语言检查通过。沿用原轨迹、夹爪换算、监控缓存、许可和传感器桥，补上 TCP 查询、物理对照、受管开口与腕部视角。

两场景实查 `/clock` 来自 clock_bridge，`/joint_states` 来自 joint_state_broadcaster，`/odom` 与 odom 到底盘的 TF 来自 base_controller。robot_state_publisher 负责其余动态关节和 `/tf_static`。`/diagnostics` 包含 controller_manager 与 system_health_monitor 的诊断，图像由 sensor_bridge 桥接。两个动态 TF 发布者各自负责不同的边。

退出手动实例后，在已加载环境的仓库根目录执行。第一行跑完整回归。其余三行可分别复测离线几何、隔离的 ROS 故障替身、实际无图形双场景。后者检查候选域是否空闲并创建独立分区，先验净空再启用。故障替身覆盖暂停、时钟回退、数据过期、控制器拒绝、堵转、取消竞态、迟到句柄与超时，不向仿真话题混发状态。

```bash
PYTEST_ADDOPTS=-s scripts/test.sh
/usr/bin/python3 -m pytest -q -s ros2_ws/src/embodied_bringup/test/test_arm_geometry.py
/usr/bin/python3 -m pytest -q -s ros2_ws/src/embodied_tools/test/test_robot_api.py
/usr/bin/python3 -m pytest -q -s ros2_ws/src/embodied_bringup/test/test_arm_lab.py
```

下一阶段可复用 B、F、C、控制器顺序与动作生命周期。任意位姿、连续碰撞检查、负载、接触夹持、硬件和真实标定均未验证。
