#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
load_jazzy
cd "$WS"
# 增量构建，保留传入参数边界和 colcon 的退出状态。
exec colcon build --symlink-install "$@"
