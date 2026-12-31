#!/usr/bin/env bash
# 仅供同目录的脚本加载，统一路径和环境处理，不依赖调用者的工作目录。
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
# WS 和 PACKAGES 由加载本文件的入口脚本读取。
# shellcheck disable=SC2034
readonly WS="$PROJECT_ROOT/ros2_ws"
JAZZY_SETUP=/opt/ros/jazzy/setup.bash
# shellcheck disable=SC2034
readonly PACKAGES=(embodied_bringup embodied_control embodied_core embodied_description embodied_interfaces embodied_moveit_config embodied_simulation embodied_tools embodied_perception)

load_setup() {
    # Jazzy 和 colcon 的环境钩子会读取未定义变量，仅在加载期间关闭 nounset。
    set +u
    local status=0
    # shellcheck source=/dev/null
    source "$1" || status=$?
    set -u
    return "$status"
}

load_jazzy() {
    if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ]]; then
        echo "FAIL 已加载 $ROS_DISTRO，请在未加载其他 ROS 发行版的终端执行。" >&2
        return 1
    fi
    if [[ ! -r "$JAZZY_SETUP" ]]; then
        echo "FAIL 缺少 $JAZZY_SETUP，请按 docs/development.md 安装 ROS 2 Jazzy。" >&2
        return 1
    fi
    # 仅影响脚本进程，避免 colcon 把其他工作区或虚拟环境写入本项目。
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
    unset VIRTUAL_ENV CONDA_PREFIX PYTHONHOME
    export PATH="/usr/bin:$PATH"
    load_setup "$JAZZY_SETUP" || return 1
    # 无管理员权限时，可在仓库本地使用 colcon 安装的 Jazzy 依赖。
    if [[ -f "$PROJECT_ROOT/.ros-deps/local_setup.bash" ]]; then
        load_setup "$PROJECT_ROOT/.ros-deps/local_setup.bash" || return 1
    fi
    if [[ -f "$PROJECT_ROOT/.ros-deps/harmonic/local_setup.bash" ]]; then
        load_setup "$PROJECT_ROOT/.ros-deps/harmonic/local_setup.bash" || return 1
    fi
    if [[ "${ROS_DISTRO:-}" != jazzy ]] || ! command -v ros2 >/dev/null; then
        echo "FAIL 无法加载 ROS 2 Jazzy CLI。" >&2
        return 1
    fi
}
