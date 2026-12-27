# 从工作区到第一条心跳

## 环境配置

目标是 Ubuntu 24.04 LTS（原生或 WSL2）和 ROS 2 Jazzy。WSL2 下建议将源码放在 Linux 文件系统中，便于使用符号链接。先执行 `scripts/check_env.sh`，检查系统、WSL、编译器、系统 Python、Git、ROS 和包发现。必需项失败返回非零，平台差异或未安装可选组件仅告警。

若尚未配置 ROS 软件源，先按 [Jazzy Ubuntu deb 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 完成 locale、软件源和索引配置。有需要时再执行以下系统安装命令。

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-dev-tools build-essential cmake git python3-colcon-common-extensions
# 仅在 rosdep 尚未初始化时执行下一行
sudo rosdep init
rosdep update
```

`scripts/setup_env.sh` 默认执行只读检查，用 rosdep 从各包的 `package.xml` 解析依赖，并忽略源码树中已有的包。明确执行 `scripts/setup_env.sh --install` 才会运行 `rosdep install -y`，可能请求管理员权限。不要用 sudo 构建工作区。

模型展示还需 Xacro、robot_state_publisher、joint_state_publisher、joint_state_publisher_gui 和 RViz2。`check_urdf` 由 Jazzy 的 urdfdom 提供。依赖已在新包清单声明，缺少时使用 `scripts/setup_env.sh --install`。WSL2 图形展示需要 WSLg，无图形测试可直接运行 `scripts/test.sh`。

没有管理员权限时，可将缺失的 Jazzy 依赖从相应上游发行标签用 colcon 普通安装到仓库根目录 `.ros-deps/`，该目录由 Git 忽略。脚本在系统 Jazzy 之后、项目 Overlay 之前加载其中的 `local_setup.bash`。本机使用 Xacro 2.1.1 和两个关节状态发布器 2.4.3。正常系统安装不需要这个目录。更换依赖来源后重新构建并在新终端加载环境。

## 工作区、包和环境

Workspace 是用一套工具构建和加载若干包的目录。Package 是带名称、版本、依赖和构建类型的最小组织单元。`colcon list` 能从源码发现包，`ros2 pkg prefix` 查询的是当前环境中安装并注册的包。两者可以在不同阶段得到不同答案。

| 目录 | 产生方式和作用 |
| --- | --- |
| `ros2_ws/src/` | 维护源码和各包清单，加入 Git |
| `build/` | colcon 为各包生成编译缓存、中间文件和测试结果 |
| `install/` | 可执行程序、Python 入口、ament 包索引、环境脚本的安装空间 |
| `log/` | colcon 各次运行的日志，按包查看 `latest_build` 或 `latest_test` |

`/opt/ros/jazzy` 是提供基础库的 Underlay。构建后 `ros2_ws/install` 是 Overlay，环境搜索优先找到它提供的包。Bash 的 `source` 在当前 Shell 执行脚本，更新 PATH、AMENT_PREFIX_PATH、PYTHONPATH 等搜索路径。直接运行 `scripts/build.sh` 时子进程只继承父进程环境的副本，退出后无法把变量写回父进程。因此脚本直接执行，交互终端按 [README](../README.md) 单独 source。`setup.bash` 会加载构建时关联的下层环境，`local_setup.bash` 只叠加本层。

四个入口脚本按自身位置定位仓库，通过 `workspace.sh` 在子进程内清理已有的包搜索路径并优先使用系统 Python，拒绝混用其他 ROS 发行版。ROS 环境钩子可能读取未定义变量，因此只在 source 期间暂停 Bash 的 `nounset` 检查并保留返回码。建议在新的终端构建，避免手工叠加多个项目。

## 构建和注册

1. **rosdep** 把清单里的依赖键映射成系统包，检查或安装。它不编译项目。
2. **colcon** 发现包，根据依赖顺序调度构建、安装和测试。`scripts/build.sh` 默认传 `--symlink-install`，便于修改 Python 源码后快速运行。C++、安装规则或入口变更仍需重新构建。可用 `scripts/build.sh --packages-select embodied_core` 增量编译单个包，首次和验收前完整构建。
3. **ament** 提供 ROS 2 的构建约定、索引和测试集成。`package.xml` 的 `build_type` 告诉工具如何处理该包。`buildtool_depend` 声明构建工具，`depend` 覆盖构建和运行阶段，`exec_depend` 与 `test_depend` 分别限定运行和测试依赖。

| 包 | 阅读入口 | 关键路径 |
| --- | --- | --- |
| [embodied_core](../ros2_ws/src/embodied_core/CMakeLists.txt) | ament_cmake | CMake 查找依赖、指定 C++17、生成目标并安装到 `lib/embodied_core`。`BUILD_TESTING` 控制 GoogleTest 注册。`ament_package()` 注册包。 |
| [embodied_tools](../ros2_ws/src/embodied_tools/setup.py) | ament_python | setuptools 安装模块、清单和 `resource/embodied_tools`。这个零字节文件是 ament 索引标记，删除后会影响包发现。`console_scripts` 生成调用 `main` 的命令，`setup.cfg` 指定其安装目录。 |
| [embodied_description](../ros2_ws/src/embodied_description/CMakeLists.txt) | ament_cmake | 安装 urdf、launch、rviz 资源，注册模型、无图形启动和 TF2 集成测试。详见[建模指南](robot_description.md)。 |
| [embodied_control](../ros2_ws/src/embodied_control/setup.py) | ament_python | 安装控制配置、硬件宏、检查和演示命令。包内测试检查接口与轨迹，跨包验收见[控制指南](control.md)。 |
| [embodied_simulation](../ros2_ws/src/embodied_simulation/CMakeLists.txt) | ament_cmake | 安装场景、Launch、桥接配置和生成程序，串行运行[仿真验收](simulation.md)。 |
| [embodied_bringup](../ros2_ws/src/embodied_bringup/CMakeLists.txt) | ament_cmake | 安装统一 Launch、RViz 和 bag QoS 配置及录制回放工具，注册[标靶、断流和离线测试](sensors.md)。 |
| [embodied_interfaces](../ros2_ws/src/embodied_interfaces/CMakeLists.txt) | ament_cmake | rosidl 生成 C++ 与 Python 类型。更改接口后重建所有消费包，重新加载工作空间，见[应用接口](robot_interfaces.md)。 |

工作区的状态监控也复用这两个语言包。`embodied_core` 注册 C++ 检查器及 gtest，`embodied_tools` 安装健康节点、参数和 Launch，运行隔离故障测试。`embodied_simulation` 在既有控制回归后运行真实监控实验。复跑命令见[监控指南](monitoring.md)。

## 跟踪一条消息

打开[发布程序](../ros2_ws/src/embodied_core/src/heartbeat_publisher.cpp)。`ros2 run` 根据包索引定位程序，`rclcpp::init` 初始化上下文，构造函数创建名为 `heartbeat_publisher` 的 Node。`declare_parameter<double>` 读取启动参数 `frequency_hz`，默认 `1.0`。用浮点字面量如 `4.0`，整数 `4` 的参数类型不同。参数只读，修改频率需重启。内部函数 [heartbeat_period](../ros2_ws/src/embodied_core/src/heartbeat_period.hpp) 在转成整数纳秒前拒绝非有限值、非正值和定时器范围外的周期。

`create_wall_timer` 使用实际经过的时间触发，执行器在 `spin` 中调度回调。回调递增序号并写入 `UInt64.data`。Topic 是按名称和类型匹配的异步数据通道，发布端无需持有接收端引用。启动时加 `--ros-args --log-level debug` 可观察发布日志。

在[订阅程序](../ros2_ws/src/embodied_tools/embodied_tools/heartbeat_subscriber.py) 中，`rclpy.init` 后创建节点并注册订阅。默认 DDS 中间件通过 discovery 在同一域中发现对端，再匹配话题、类型与 QoS。发现需要时间，启动顺序可能影响首条序号。两端使用 KEEP_LAST 深度 10、RELIABLE 和 VOLATILE。深度指定保留的样本数，可靠传输允许重传，易失性意味着晚加入者不会收到加入前的历史记录。可靠订阅无法匹配只提供 BEST_EFFORT 的发布端。

`rclpy.spin` 调度 `on_heartbeat`，本地计数按回调次数递增。Ctrl+C 后 `destroy_node` 释放该节点，`try_shutdown` 负责尚未关闭的上下文。C++ 侧通过智能指针管理定时器和发布器，并检查上下文后调用 `shutdown`。

## 测试和调试

从仓库根目录执行 `scripts/build.sh` 和 `scripts/test.sh`。后者检查构建结果、Bash 语法并运行 `colcon test --return-code-on-test-failure`、`colcon test-result --verbose`。GoogleTest 验证频率转换和边界，pytest 验证中途加入时的本地计数。接口包当前没有业务测试。模型包用 ament_cmake_pytest 注册检查，从安装空间加载 Xacro，检查四轮几何、惯性与静态支撑，并在无图形模式下验证真实 JointState 和内部 TF。

TF2 测试在本地独立 ROS 域内启动已安装的节点。单独复查可在加载工作区后执行 `/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_description/test/test_tf_integration.py`，查看同一时刻的点转换输出。其他命令见[坐标系指南](coordinate_system.md)。

要查看每个姿态的关节值、质心和支撑边距，构建后在仓库根目录执行以下命令。姿态含义见[建模指南](robot_description.md#空载静态支撑检查)。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
/usr/bin/python3 -m pytest -qs ros2_ws/src/embodied_description/test/test_description.py -k static_support
```

[跨包测试](../scripts/test_heartbeat.py) 启动实际安装的 C++ 程序并运行继承生产回调的 Python 节点。测试仅在本机发现对端，重映射至独立话题，每组最多等 15 秒接收 5 条递增消息。用单调时钟测量 4 个间隔，允许 20% 调度偏差，覆盖默认 1 Hz 和参数 4 Hz。另检查零值和负值的退出码和报错。退出时发送 SIGINT、等待回收，超时强制结束。手工示例另测默认话题和两个命令行入口。

新终端中加载两层环境，启动 README 的示例后执行以下命令。

```bash
ros2 pkg executables embodied_tools
ros2 node list
ros2 node info /heartbeat_subscriber
ros2 param get /heartbeat_publisher frequency_hz
ros2 topic info /embodiedos/dev/heartbeat --verbose
ros2 topic echo /embodiedos/dev/heartbeat --once
ros2 topic hz /embodiedos/dev/heartbeat
```

| 现象 | 排查顺序 |
| --- | --- |
| 找不到包或命令 | 在 `ros2_ws` 执行 `colcon list`，重建后在新终端 source，再用 `ros2 pkg prefix embodied_core` 确认指向本项目。检查 CMake 安装目标或 Python 入口。 |
| rosdep 找不到规则 | 检查清单依赖键、Jazzy 软件源和 `rosdep update` 结果。`ament_python` 是构建类型，Python 包使用 setuptools 构建。 |
| rclpy 导入失败 | 核对 `/usr/bin/python3 -c 'import rclpy'`，退出不兼容的虚拟环境，重新加载 Jazzy。 |
| 有节点但无数据 | 比较各终端的 ROS_DOMAIN_ID、发现范围、话题重映射和类型，用 verbose 查看 QoS。若新建的命令行节点只发现部分端点，可重试 `ros2 topic info /embodiedos/dev/heartbeat --no-daemon --spin-time 2`，并等待 hz 积累多个样本。旧的 ROS_LOCALHOST_ONLY 在 Jazzy 可能触发警告，使用统一的 ROS_AUTOMATIC_DISCOVERY_RANGE。 |
| 频率异常或测试失败 | 检查是否存在多个发布端、系统负载和参数类型。查看 `ros2_ws/log/latest_test` 和 `ros2_ws/build` 中的测试报告，修复后重建重测。 |

## Jazzy 官方资料

按本仓库的阅读顺序参考 ROS 2 文档 Jazzy 分支的[工作区](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.rst)、[C++ 发布与订阅](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.rst)、[Python 发布与订阅](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.rst) 和 [rosdep](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/Rosdep.rst)。
