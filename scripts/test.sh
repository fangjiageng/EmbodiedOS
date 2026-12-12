#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/workspace.sh"
load_jazzy
cd "$WS"
if [[ ! -f install/setup.bash || ! -d build ]]; then
    echo "缺少构建结果，请先执行 scripts/build.sh。" >&2
    exit 1
fi
load_setup "$WS/install/setup.bash"
for package in "${PACKAGES[@]}"; do
    if [[ ! -d "build/$package" ]] || ! ros2 pkg prefix "$package"; then
        echo "请先完整构建 $package。" >&2
        exit 1
    fi
done

# 独立运行各组检查，保留失败状态，同时打印其余测试的诊断信息。
status=0
for script in "$PROJECT_ROOT"/scripts/*.sh; do
    bash -n "$script" || status=1
done
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon test --return-code-on-test-failure || status=1
colcon test-result --verbose || status=1
# 集成测试依赖两个已安装的包，放在包外，避免 colcon 重复收集。
timeout -k 5s 60s /usr/bin/python3 -m pytest -q -s "$PROJECT_ROOT/scripts/test_heartbeat.py" || status=1
if (( status )); then
    echo "FAIL 测试失败，请查看上面的语法、包测试和通信测试结果。" >&2
else
    echo "PASS Shell 语法、包测试和跨语言通信测试全部通过。"
fi
exit "$status"
