#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"

failed=0
fail() {
    echo "FAIL [必需] $*" >&2
    failed=1
}

# 逐项报告，方便一次找齐缺失的工具。
check_tool() {
    local version
    if version=$("$@" 2>&1); then
        echo "PASS [必需] ${version%%$'\n'*}"
    else
        fail "$1 不可用 ($version)"
    fi
}

source /etc/os-release
if [[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 ]]; then
    echo "PASS [目标平台] $PRETTY_NAME"
else
    echo "WARNING [目标平台] 当前 $PRETTY_NAME，推荐 Ubuntu 24.04 LTS"
fi
if grep -qi microsoft /proc/sys/kernel/osrelease; then
    echo "PASS [环境] WSL ($(uname -r))"
else
    echo "PASS [环境] 未检测到 WSL ($(uname -r))"
fi

echo "当前 ROS_DISTRO=${ROS_DISTRO:-未加载}"
# 即使没有 ROS 也继续诊断其他必需工具。
if load_jazzy; then
    echo "PASS [必需] ROS 2 $ROS_DISTRO ($(command -v ros2))"
else
    fail "Jazzy 环境不可用"
fi

check_tool /usr/bin/python3 --version
for tool in gcc g++ cmake git; do
    check_tool "$tool" --version
done
if version=$(rosdep --version); then
    echo "PASS [必需] rosdep $version"
else
    fail "缺少 rosdep，请安装 python3-rosdep"
fi
if command -v colcon >/dev/null; then
    check_tool /usr/bin/python3 -c 'from importlib.metadata import version; print("colcon-core", version("colcon-core"))'
else
    fail "缺少 colcon，请安装 python3-colcon-common-extensions"
fi

if [[ -d "$WS/src" ]]; then
    echo "PASS [必需] Workspace $WS"
    cd "$WS"
    if names=$(colcon --log-base /dev/null list --base-paths src --names-only); then
        for package in "${PACKAGES[@]}"; do
            if grep -Fxq "$package" <<<"$names"; then
                echo "PASS [必需] 发现 $package"
            else
                fail "未发现 $package"
            fi
        done
    else
        fail "colcon list 无法扫描 src"
    fi
else
    fail "缺少 $WS/src"
fi

# 软件包依赖可由后续 rosdep install 补齐，预检查不阻塞安装。
for package in xacro urdf robot_state_publisher joint_state_publisher joint_state_publisher_gui rviz2 \
    tf2 tf2_ros tf2_ros_py tf2_geometry_msgs tf2_tools geometry_msgs sensor_msgs; do
    if ros2 pkg prefix "$package" >/dev/null 2>&1; then
        echo "PASS [模型] $package"
    else
        echo "WARNING [模型] 缺少 $package，请执行 scripts/setup_env.sh --install"
    fi
done

if command -v check_urdf >/dev/null; then
    echo "PASS [模型] check_urdf"
else
    echo "WARNING [模型] 请通过 rosdep 安装 urdfdom"
fi

# 首次安装前允许依赖缺失，完整构建和测试需要 Harmonic。
if versions=$(gz sim --versions 2>/dev/null) && [[ $versions == 8.* ]]; then
    echo "PASS [仿真] Gazebo Sim $versions"
else
    echo "WARNING [仿真] 未检测到 Gazebo Sim 8"
fi
for package in gz_ros2_control controller_manager joint_state_broadcaster diff_drive_controller \
               joint_trajectory_controller parallel_gripper_controller ros2controlcli; do
    if ros2 pkg prefix "$package" >/dev/null 2>&1; then
        echo "PASS [控制] $package"
    else
        echo "WARNING [控制] 缺少 $package，请执行 scripts/setup_env.sh --install"
    fi
done
for package in ros_gz_bridge ros2bag rosbag2_py rosbag2_storage_mcap; do
    if ros2 pkg prefix "$package" >/dev/null 2>&1; then
        echo "PASS [观测] $package"
    else
        echo "WARNING [观测] 缺少 $package，请执行 scripts/setup_env.sh --install"
    fi
done
exit "$failed"
