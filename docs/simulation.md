# Task 04 · Gazebo Harmonic 被动仿真

> [Task 12 侧桌](pick_and_place.md)由 bringup 显式传入 `pick_layout:=cube` 或 `empty`，只在启动前修改临时世界副本。默认 `off` 保持原布局。

> `manipulation_lab` 已在桌面左侧增加五个独立碰撞体组成的开口托盘。要让规划器也看到这些物体，请用[受管实验室](planning_scene.md)执行显式同步。默认被动仿真不启动 MoveIt。


本文对应默认的 `use_control:=false`，观察重力、惯性、接触和自然消能。机器人没有驱动、制动、机械臂保姿或夹爪控制器。先看空场中的自由落地，再进入室内和工作台场景。机器人尺寸的来源见[建模指南](robot_description.md)。

此入口默认 `use_sensors:=false`。指定 `use_sensors:=true` 时，只在当次世界副本里加载 Sensors 与 Imu，传感器配置从同一个机器人描述展开。整机、降分辨率、EGL 和只读回放见[传感器指南](sensors.md)。

## 安装与复现

在仓库根目录执行。Ubuntu 24.04 使用 ROS 2 Jazzy 的 vendor 包和系统 Python。首次配置 rosdep 见[开发指南](development.md)。常规安装可用 `scripts/setup_env.sh --install`，由 rosdep 按清单安装，包括 ros_gz_sim、ros_gz_bridge、Gazebo 和 Python Protobuf。已有可用本地依赖时直接检查即可。

```bash
scripts/setup_env.sh
scripts/build.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
gz sim --versions
gz sdf --versions
ros2 pkg prefix ros_gz_sim
ros2 pkg prefix ros_gz_bridge
ros2 launch embodied_simulation simulation.launch.py --show-args
```

本次 WSL2 环境没有免密系统安装权限，按现有 Jazzy 和 Ubuntu 源解析包，在仓库忽略目录 `.ros-deps/harmonic` 解包。脚本检测本地环境，构建后的 setup 会连同下层环境一起加载。新机器优先走 rosdep，仓库不分发这些二进制文件。加载错误时确认 `/usr/bin/python3 -c "from gz.transport13 import Node"` 能成功。不要叠加其他 ROS 发行版或 Gazebo Classic。

## 启动、控制与退出

终端一在加载上述两层环境后任选一条。每次只开一个实例，等日志出现 `embodied_bot ready, initial=True`。用 Ctrl+C 退出，等待进程结束后重复命令完成干净重启，也可切换 world。启动其他展示或 TF 演示前同样先退出。

```bash
ros2 launch embodied_simulation simulation.launch.py world:=empty_world
ros2 launch embodied_simulation simulation.launch.py world:=indoor_room gui:=false
ros2 launch embodied_simulation simulation.launch.py world:=manipulation_lab paused:=true
ros2 launch embodied_simulation simulation.launch.py gui:=false use_rviz:=true spawn_x:=0.4 spawn_yaw:=0.7
```

| 参数 | 默认值与约定 |
| --- | --- |
| world | empty_world，仅支持下表三个世界 |
| gui / use_rviz | true / false，均关闭时可在无桌面的服务端运行 |
| paused | false，设为 true 时在零步完成创建并保持暂停 |
| spawn_x / spawn_y / spawn_z | 0 / 0 / 0.003，单位 m，均为世界系绝对位置。覆盖时自行避开障碍 |
| spawn_yaw | 0 rad，绕世界 +Z，正角将机器人前向 +X 转向 +Y |
| bridge_joint_states | true，关闭时保留时钟、静态 TF 和 Gazebo 原生关节数据 |

终端二从仓库根目录执行。将 w 换成终端一的 world 名。若自定义 ROS_DOMAIN_ID 或 GZ_PARTITION，两终端保持一致。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
w=empty_world
control_world() {
    gz service -s "/world/$w/control" --reqtype gz.msgs.WorldControl \
        --reptype gz.msgs.Boolean --timeout 4000 --req "$1"
}
control_world 'pause: true'
gz topic -t "/world/$w/stats" -e -n 1
control_world 'pause: false'
# 原生重置，保持暂停以便检查初始状态
control_world 'pause: true, reset: {all: true}'
# 看到终端一的 initial=False 后再运行
control_world 'pause: false'
```

`data: true` 只说明服务接受请求。用 stats 核对 paused、iterations 和 sim_time，暂停时观察后两者保持不变，恢复后确认继续增长。GUI 左下角也提供播放和单步。

本机 Sim 8.15.0 的 reset.all 回退时间和步数，恢复世界文件里的物体，移除运行时创建的机器人。重置期间可见旧 Link ID 的 `Failed to find link` 警告。生成节点用单调墙钟每约 0.5 s 查询 scene/info，确认机器人缺失才补建一次。手动删除机器人也会触发补建。等待新实体可避免时钟先回零、旧实体仍可见的竞争。暂停重置后再恢复，测试检查关节和动态 TF 时间戳回到新纪元。长期开启的 TF 客户端需在时间回退时清空历史缓存。

**需要重新采集接触数据时请干净重启。** 实测原生重置后地面接触诊断话题可能消失。退出后重开会重新载入系统插件、世界和桥接。测试在每次原生重置前完成物理采样，另行验证同名世界重启。

## 从 Xacro 到物理步进

1. [simulation.launch.py](../ros2_ws/src/embodied_simulation/launch/simulation.launch.py) 的 start 从 ament 安装索引定位资源，检查世界名与出生值。每次只展开一次 [embodied_bot.urdf.xacro](../ros2_ws/src/embodied_description/urdf/embodied_bot.urdf.xacro)，开启 simulation 分支。普通展示与 TF Demo 保持默认关闭。
2. Launch 分别管理前台 `gz sim -s` 和可选 `gz sim -g`，可独立排查服务端、GUI 失败和退出状态。robot_state_publisher 接收 URDF，按 transient local QoS 发布 /robot_description，稍晚加入的生成节点也能取得同一份内容。
3. [robot_spawn.py](../ros2_ws/src/embodied_simulation/scripts/robot_spawn.py) 使用 Gazebo Transport 的 EntityFactory 向指定世界的 create 发送 URDF，禁止自动改名。先等描述与服务可用，再查重、请求创建、确认场景中只有一个 embodied_bot。等时钟和启用的关节桥收到有效数据后决定是否开始步进。这里使用官方创建服务以直接检查布尔响应和实体。创建就绪等待预算 25 墙钟秒，单次请求最多 3 秒。实例失败时由 Launch 关闭自身进程，5 秒后升级到 SIGTERM，再等 3 秒可升级到 SIGKILL。
4. SDFormat 在创建时将 URDF 转为 SDF。显式配置的 Physics 负责步进，UserCommands 提供动态创建，SceneBroadcaster 同步场景和位姿，Contact 提供地面诊断。步长 1 ms，目标实时系数 1，重力沿 −Z 为 9.81 m/s²。实时系数用仿真时间增量除以对应的单调墙钟时间，不计启动与暂停。
5. [bridge.yaml](../ros2_ws/src/embodied_simulation/config/bridge.yaml) 只把 Gazebo JointStatePublisher 的 `gz.msgs.Model` 转成 `sensor_msgs/msg/JointState`。另一个桥只把当前世界的 `/world/<world>/clock` 转成 ROS `/clock`，保留仿真时间戳。两路均单向，可独立停用关节桥。RSP、生成节点和 RViz 设置 use_sim_time。ROS 展示关节发布器和 Task 03 的测试 odom 会造成反馈或参考系冲突，仿真入口不启动它们。
6. RViz 固定系为 base_footprint，可查看机械臂和手指相对底盘的姿态。世界中的底盘运动由 Gazebo pose/info 核验。世界真值没有发布为里程计或全局 TF。

### 模型折叠与物理选择

可在已加载环境的终端复查中间结果。临时文件不写入源码树。

```bash
out=$(mktemp -d)
xacro "$(ros2 pkg prefix --share embodied_description)/urdf/embodied_bot.urdf.xacro" simulation:=true -o "$out/robot.urdf"
check_urdf "$out/robot.urdf"
gz sdf -p "$out/robot.urdf" > "$out/robot.sdf"
gz sdf -k "$(ros2 pkg prefix --share embodied_simulation)/worlds/empty_world.sdf"
```

本机 SDFormat 14.9.0 转换无警告。9 个固定关节折叠后保留 13 个物理 Link、17 个碰撞体、12 个活动关节，总质量 16.63 kg。底盘和固定附件合为 11.03 kg，原点仍在 base_footprint，箱体中心上移 95 mm，底面离地 35 mm。参考帧没有额外配重，ROS 仍保留固定 TF。腕部法兰与掌部合并时需先把惯量旋转到同一坐标系，再按平行轴定理核验。

四轮轴向均为 +Y，轮心坐标为 (±0.18, ±0.21, 0.075) m，半径 75 mm，宽 45 mm。轮底在模型 z=0，出生只需留 3 mm。无驱动时机械臂从零位自然下摆。初次未开启自碰撞且无阻尼时指尖进入箱体范围，约 5.4 秒移动 111 mm。现仅在仿真开启自碰撞，臂轴 1 至 6 的粘性阻尼依次为 0.5、1.8、0.7、0.03、0.09、0.01，轮轴均为 0.01 N·m·s/rad。近端承担较大负载。DART 中观察到下摆消能和轮轴自由转动。相邻连接件按引擎的碰撞过滤规则处理。

右指在 URDF 和转换后的 SDF 中均以左指为源，倍率 1，偏置 0，两指轴向相反，行程各 0 至 40 mm。**DART 在本机明确报告不支持 mimic constraint**，两指的原始位移都来自物理反馈。被动闭合时二者都接近零仍有细小差别。RSP 依据描述和收到的关节值计算 TF，展示滑块联动无法证明物理约束。对照试运行 Bullet Featherstone 时底盘约 4.9 秒移动 54 mm，仍有漂移，当前沿用默认 DART。物理联动未通过验收。

### 三个世界

均采用本地基本几何体。下表位置在世界坐标系中，单位为 m。

| [世界文件](../ros2_ws/src/embodied_simulation/worlds) | 尺寸和初始位置 |
| --- | --- |
| empty_world | ground 为 12 × 12 的水平碰撞面，顶面 z=0，出生点在中央 |
| indoor_room | room 约 6 × 5，高 2，东墙门洞净宽 1.2，轮胎外宽 0.465。desk 桌面中心位于 (1.3, 1.55)，桌高 0.72。obstacles 下的 crate 位于 (1.45, −1.15)，cabinet 位于 (−1.6, 1.4) |
| manipulation_lab | workbench 台面 0.54 × 1.10，高 0.32，近边 x=0.38。cube 边长 0.06，中心 (0.48, 0.1, 0.375)。cylinder 半径 0.035、高 0.10，中心 (0.51, −0.12, 0.395)。两物体各 0.12 kg，底部离台面 25 mm，目标中心高度 0.35 和 0.37 |

## 读数据和复跑验收

保持终端一运行。终端二完成环境加载、设置 w 后，分别检查发布者、时间、关节和 TF。tf2_echo 用 Ctrl+C 结束。

```bash
gz topic -l
gz topic -i -t "/world/$w/clock"
gz topic -i -t /model/embodied_bot/joint_state
gz topic -e -n 1 -t "/world/$w/pose/info"
gz topic -e -n 1 -t "/world/$w/model/ground/link/floor/sensor/floor_contacts/contact"
ros2 topic info /clock -v
ros2 topic echo /clock --once
ros2 topic echo /joint_states --once
ros2 param get /robot_state_publisher use_sim_time
ros2 run tf2_ros tf2_echo arm_link_1 arm_link_2 --ros-args -p use_sim_time:=true
```

先启动物理步进再查看接触。四个轮名应出现在地面碰撞对中。TF 的 pitch 对应第二臂轴角度，直接对照要取同一仿真时刻。分别执行两次 echo 往往采到不同时刻。

从仓库根目录执行完整回归，或在加载环境后执行以下单包检查。CI 用相同的 scripts/test.sh，包括无桌面物理测试。测试会启动真实进程，无需先手动启动仿真。

```bash
scripts/test.sh
# 单独查看采样结果
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_simulation/test/test_worlds.py
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_simulation/test/test_simulation.py
```

[静态测试](../ros2_ws/src/embodied_simulation/test/test_worlds.py)从安装目录检查世界、碰撞、惯量、关节、限位和转换警告。[集成测试](../ros2_ws/src/embodied_simulation/test/test_simulation.py)在临时目录隔离 ROS_DOMAIN_ID 和 GZ_PARTITION，共用隔离参数连续运行空场、关闭关节桥的空场、室内和工作台。测试进程组只管理自己启动的程序。检查使用单调墙钟截止时间，CTest 对集成组另设 330 秒总上限。

- 按 /clock 和世界步数采足 30、10、10 仿真秒，暂停后以墙钟观察至少 0.8 秒，并确认仍收到暂停的 stats。每个世界都做恢复、暂停重置、单次补建和新时间戳 TF 验证。
- 全程检查数值、臂指限位、姿态、轮地碰撞对与底盘高度。空场末 10 秒、其余末 5 秒测稳定性。相对窗口起点的最大平面偏移小于 20 mm，高度峰峰值小于 5 mm，横滚和俯仰绝对值各小于 5°。这些是本项目识别持续漂移、跳动与翻倒的排查线，参考轮半径 75 mm、离地间隙 35 mm 和水平地面条件选取。
- 四轮同帧接触记录间隔小于 200 仿真毫秒。记录可证明采样时刻的碰撞对，无法证明轮载相等或采样之间从未离地。两个桌面物体在 1 秒后各坐标与预期值相差小于 2 mm。
- 关节桥检查 12 个名称、数组、有限值、时间顺序和接收频率。取下摆期间 arm_joint_2 的原始位置、ROS 位置和 TF 四元数。在同一毫秒比较，最大差小于 10⁻⁶ rad。原始两指分别采样，同时记录 TF 中的横向位置。

## 故障定位顺序

| 现象 | 优先检查 |
| --- | --- |
| 找不到包、世界或插件 | 确认 Jazzy、gz sim 8 和两层 setup，再看 `ros2 pkg prefix --share embodied_simulation` 下的 worlds、config 与 launch。新增文件需重建。先解决服务端日志中第一条加载错误 |
| 无机器人、创建超时 | 先用 `gz service -l` 找对应 world 的 create、scene/info 和 control，再看 /robot_description、实体重名和分区。确认只有一个服务端。缺失资源或非法参数应使启动非零退出 |
| 穿地、车轮悬空、臂突然折叠 | 比对地面顶面、spawn_z 和轮底，再核对转换后的碰撞体、关节轴、惯量和初始重叠。重力下摆可预期，持续越限、穿透或漂移需要重新检查自碰撞和阻尼 |
| 时钟停住、桥无反馈 | 先看 stats 的 paused 和 iterations，再查世界时钟、JointStatePublisher 原生类型、桥接方向、ROS 发布者数量和 QoS。检查 bridge_joint_states、两终端隔离变量及 use_sim_time。重置后检查新时间戳 |
| WSLg 黑屏或闪退 | 先以 gui:=false 验证服务端和桥，再看 DISPLAY、WAYLAND_DISPLAY、OpenGL 及 ~/.gz/rendering/ogre2.log。可只对本次命令加 `LIBGL_ALWAYS_SOFTWARE=1`。本次 WSLg 实际使用 Mesa llvmpipe 和 OGRE2，GUI 帧率与物理实时系数分开判断 |

## 切换到受控模式

关闭当前实例后，按[控制指南](control.md)添加 `use_control:=true`。该模式复用世界、模型、时钟桥与内部 TF，自动覆盖 `bridge_joint_states` 并关闭原关节桥，改用 joint_state_broadcaster。底盘控制器独占 odom → base_footprint。DART 的原生 mimic 限制仍在，gz_ros2_control 通过从动轴速度驱动右指，测试独立测量两个物理 Link。

本页的自由下摆、被动复位和缺失重建流程只适用于被动模式。受控启动会先零指令步进以完成激活。整场重置导致模型移除时，受控实例退出，需重新启动。

进一步阅读可对照 [Harmonic 安装](https://gazebosim.org/docs/harmonic/ros_installation/)、[URDF 加载](https://gazebosim.org/docs/harmonic/spawn_urdf/)、[ROS 2 桥接](https://gazebosim.org/docs/harmonic/ros2_integration/) 和 [JointStatePublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointStatePublisher.html)。
