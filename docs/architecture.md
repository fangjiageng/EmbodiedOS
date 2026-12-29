# EmbodiedOS 软件架构

## 当前实现

工作区包含八个包。`embodied_description` 维护 EmbodiedBot 唯一的 Xacro 模型、可视化 Launch 和 RViz2 配置。它使用标准节点发布模型内部变换和展示关节状态，独立于开发心跳。

`embodied_core` 用 rclcpp 发布 `std_msgs/msg/UInt64`，`embodied_tools` 用 rclpy 订阅，两者通过 `/embodiedos/dev/heartbeat` 相连，互不链接。`embodied_interfaces` 只定义和生成共享类型，心跳不依赖它。工作区之外的脚本负责构建与跨包验证。

### TF2 基础设施

`robot_state_publisher` 独占模型内部变换。它由 URDF 得到固定边，由 `/joint_states` 得到活动边。普通展示以 `base_footprint` 为根。仅 `tf_demo.launch.py` 可在上方附加固定测试边 `odom → base_footprint`。真实里程计或状态估计模块接管该边时必须停用测试发布器。

演示入口复用展示 Launch，按需启动 `embodied_core` 和 `embodied_tools` 的独立查询器以及点转换节点。这些 TF 工具只使用标准 ROS 接口，不反向依赖描述包。每个消费者持有自己的 TF 缓存。感知依观测时间把光学点转入底盘系，操作模块可再转入臂座或工具系，导航将使用连续里程计参考和未来的地图参考。见[坐标系与发布职责](coordinate_system.md)。

### 被动物理仿真

`embodied_simulation` 从安装空间读取 `embodied_description` 的模型与 RViz 配置。启动时把同一份 URDF 交给内部 TF 发布器和 Gazebo。Gazebo 服务端持有场景、重力、接触和关节状态，GUI 是可选客户端。生成节点只负责创建和重置后的缺失检查。

- `/world/<world>/clock` 经单向桥提供 ROS `/clock`，仿真消费者使用仿真时间。
- Gazebo 的 JointStatePublisher 经独立单向桥提供 `/joint_states`。状态发布器据此更新内部 TF。可关闭关节桥以移交反馈职责。
- 世界位姿和地面接触保留在 Gazebo Transport，供[仿真测试](simulation.md)读取。仿真没有临时 odom、展示关节源或世界真值 TF。

### 受控仿真

`embodied_simulation` 依赖 `embodied_description` 和 `embodied_control`。仅在 `use_control:=true` 时传入安装后的接口宏与控制器参数。描述包保持独立，控制包只通过标准接口和 Gazebo Transport 消费反馈。演示、键盘和诊断共用控制包中的连接检查，TF 工具无需引入控制依赖。

- Gazebo 插件持有唯一的 controller_manager。生成节点先检查仿真硬件，再启动广播器与三个执行控制器。详见[控制指南](control.md)。
- 共用时钟桥，关闭 ROS 关节桥。joint_state_broadcaster 独占关节反馈，robot_state_publisher 继续维护模型内部变换。base_controller 通过四轮位置积分生成 /odom 和 odom → base_footprint。
- 世界位姿仅作独立验收。四轮转向的侧滑会引入航向误差，后续接入外部观测时需保留测量时间和来源。

### 状态与健康监控

[独立监控入口](monitoring.md)安装在 `embodied_tools`，单向依赖 `embodied_core`。两节点与仿真分开启动。C++ 只读 URDF、关节与里程计，按名称维护最近的有效值和各自时间，向 `/embodiedos/monitoring/components` 发布分组诊断。Python 只订阅这一路组件诊断，结合 /clock、TF2 和异步 ListControllers 结果，在 `/diagnostics` 上发布 `embodiedos/` 前缀的项目诊断。控制器管理器原来的诊断保持独立。

两端使用单调时钟驱动诊断，源数据年龄按仿真时间计算。关节桥、里程计及控制器的要求由启动模式显式确定。监控既不接管控制资源，也不提供运动许可。高频反馈继续使用原始标准消息。

### 应用接口与命令边界

`embodied_interfaces` 通过 rosidl 生成共享类型。C++ 监控从校验后的缓存向内部话题 `/embodiedos/monitoring/observation` 输出单次完整关节采样和里程计。Python `robot_api` 合并观测、项目诊断和任务状态，独占发布 `/robot/state`。查询服务和发布者共享不可变快照。依赖方向为 core → interfaces、tools → interfaces / core / control，接口包不依赖任何业务包。

[预设 Action](robot_interfaces.md)用 Task 05 的姿态和轨迹生成器调用机械臂控制器。许可、任务槽位与清理由同一执行器管理。应用与本地 Task 05 客户端互斥，控制器原生端点仍可独立调用。[净开口 Action](arm_kinematics.md)复用同一执行槽，驱动标准平行夹爪控制器。应用不代理底盘，也不提供硬件急停。启动应用不生成机器人，也不启动监控。

### 传感器与独立回放

`embodied_bringup` 组合原仿真、健康监控、应用入口与可选 RViz。仿真从安装目录注入传感器和世界插件，`sensor_bridge` 单向输出标准消息。控制器和 RSP 继续各自负责原有反馈与 TF。`embodied_tools/sensor_monitor` 只读取 ROS 观测和安装 TF，通过独立组件话题接入诊断，避免改变运动许可。回放入口只启动观察端，播放器按白名单提供录制的唯一时钟、TF、静态描述和测量，详见[传感器指南](sensors.md)。

### 空场机械臂规划

`embodied_bringup` 仅在 `use_moveit:=true` 时组合 `embodied_moveit_config` 与原受控空场。`move_group` 从既有机器人描述加载固定基座模型，提供 IK、规划与场景查询。`embodied_tools` 的 `robot_api` 持有唯一预览和执行槽，校验并定时后发布轨迹，得到许可和对应编号才发送到 `arm_controller`。完整流程见 [MoveIt 2](moveit2.md)。

### 模型的下游依赖

MoveIt 2 以 `arm_base_link` 到 `tool0` 为规划链。Nav2 需要底盘轮廓和 `base_footprint`、`base_link` 的约定，感知模块依据相机光学系、雷达和 IMU 安装坐标解释观测。详细尺寸和坐标见[机器人建模指南](robot_description.md)。

## 长期目录规划

下图包含未来模块。只在开发任务需要时创建相应目录。

```text
EmbodiedOS/
├── README.md             项目入口
├── AGENTS.md             协作规范
├── .gitignore            排除本地生成物
├── .github/
│   └── workflows/        CI 调用项目脚本
├── docs/                 设计、开发与进度
├── scripts/              项目级自动化
├── ros2_ws/
│   └── src/              仅放 ROS 2 软件包
│       ├── embodied_description/
│       ├── embodied_bringup/
│       ├── embodied_simulation/
│       ├── embodied_control/
│       ├── embodied_interfaces/
│       ├── embodied_core/
│       ├── embodied_sensors/
│       ├── embodied_tools/
│       ├── embodied_localization/
│       ├── embodied_navigation/
│       ├── embodied_perception/
│       ├── embodied_manipulation/
│       ├── embodied_skills/
│       ├── embodied_task/
│       └── embodied_tests/
├── intelligence/
│   ├── agent/            任务推理与工具选择
│   ├── policies/         学习策略与推理接口
│   ├── models/           模型适配、加载与版本信息
│   └── memory/           任务历史与可检索状态
├── data/                 运行记录、数据集与采集结果
├── experiments/          算法复现、配置与离线评估
└── assets/               有来源记录的可复用静态资源
```

## 层次与依赖方向（规划）

下表省略包名前缀 `embodied_`。上层通过明确接口调用下层，状态和观测沿相反方向返回。

| 层 | 职责与边界 |
| --- | --- |
| 机器人基础设施 | `description` 描述连杆、关节及坐标关系。`interfaces` 管理标准类型无法表达的共享契约。`core` 提供通用运行节点。`bringup` 选择参数与启动组合，下层包不反向依赖启动配置。 |
| 仿真与硬件抽象 | `simulation` 使用机器人描述和场景资源接入仿真。`sensors` 对接传感器驱动并输出统一时间戳、坐标系和观测。仿真与实机在启动时切换，上层复用相同消息与关节接口。 |
| 控制 | `control` 管理控制器、关节状态和硬件适配，依赖模型中的关节定义，在控制层内隔离设备实现。 |
| 感知与定位 | `perception` 将观测转为对象和场景信息。`localization` 使用观测、里程计及坐标变换估计位姿，后续可接入建图。 |
| 导航与操作 | `navigation` 结合定位和地图规划移动。`manipulation` 根据模型、关节状态和场景规划操作。两者将执行请求交给控制层。 |
| 技能与任务执行 | `skills` 把导航与操作封装成可取消、可反馈的动作。`task` 编排技能，处理超时、失败和重试，向决策层报告结果。 |
| 具身智能与决策 | `intelligence/agent` 使用记忆、策略与模型提出目标。模型与策略保留独立的 Python 接口，决策通过任务接口提交，不直接驱动关节。 |
| 横向工具与验证 | `tools` 观察和诊断 ROS 图。`tests` 组织跨包场景和回归，单元测试仍随包维护。业务包不依赖测试包。 |

## 跨边界约定

优先复用标准消息。连续状态走 Topic，短请求用 Service，需要反馈与取消的长任务用 Action。[应用接口契约](robot_interfaces.md)定义字段、单位、坐标系和错误语义。ROS 侧负责序列化并在边界转换为独立算法可以处理的数据结构，避免模型库成为所有 ROS 包的运行依赖。

`experiments/` 可以读取 `data/`、调用独立算法并写出评估结果，机器人运行路径不导入实验脚本。大型数据、权重和运行记录保存在 Git 外，仓库保留获取说明、版本与小型测试样本。`assets/` 存放可共享的静态资源，包运行时所需文件必须通过包安装并从 share 目录定位。
