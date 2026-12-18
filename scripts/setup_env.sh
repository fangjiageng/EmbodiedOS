#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"

if (( $# > 1 )) || [[ ${1:-} != "" && $1 != --install ]]; then
    echo "用法: $0 [--install]（默认仅检查）" >&2
    exit 2
fi
if ! "$PROJECT_ROOT/scripts/check_env.sh"; then
    echo "请先按 docs/development.md 配置 Jazzy、ros-dev-tools 和 build-essential。" >&2
    exit 1
fi
load_jazzy
cd "$WS"
deps=(--from-paths src --ignore-src --rosdistro jazzy)
# 只有明确指定 --install 才允许 rosdep 调用系统包管理器。
if [[ ${1:-} == --install ]]; then
    echo "正在安装 package.xml 声明的依赖，可能需要管理员权限。"
    rosdep install "${deps[@]}" -y
else
    echo "仅检查依赖。如需安装缺少的依赖，请执行 scripts/setup_env.sh --install"
fi
# 本地解包的 Jazzy Python 依赖没有 dpkg 记录，仅在实际可导入时计入。
if [[ -f "$PROJECT_ROOT/.ros-deps/harmonic/local_setup.bash" ]] \
    && /usr/bin/python3 -c "from gz.msgs10.entity_factory_pb2 import EntityFactory"; then
    echo "PASS 本地 Gazebo Protobuf 消息可用，单独验证 python3-protobuf。"
    deps+=(--skip-keys python3-protobuf)
fi
if ! rosdep check "${deps[@]}"; then
    echo "请检查上方缺失项。首次使用需 sudo rosdep init，之后用普通用户执行 rosdep update。" >&2
    exit 1
fi
