#!/usr/bin/env bash
set -euo pipefail

# 最小质量门禁：文档一致性 + 两个离线数值自检。
# 需先完成 colcon build；不跑完整 lint，既有格式差异见质量审计报告。

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

python3 docs/tools/check_docs.py

# ROS 的 setup.bash 引用了未定义的环境变量，source 期间临时关闭 nounset。
set +u
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source install/setup.bash
set -u

(
  cd build/arm_controller
  ctest -R 'waypoint_planner_test|base_compensator_test' --output-on-failure
)
