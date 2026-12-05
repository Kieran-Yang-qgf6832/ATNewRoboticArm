#!/usr/bin/env bash
set -euo pipefail

# 最小质量门禁：文档一致性 + 两个离线数值自检。
# 需先完成 colcon build；不跑完整 lint，既有格式差异见质量审计报告。

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

python3 docs/tools/check_docs.py

# 任务步骤类型文档必须与 kStepTable 一一对应，避免新增类型只改代码不改文档。
python3 - <<'PY'
from pathlib import Path
import re

root = Path('.')
source = (root / 'src/tasks/executor/step_types.cpp').read_text(encoding='utf-8')
block = re.search(r'kStepTable\[\]\s*=\s*\{(.*?)\n\};', source, re.S)
if block is None:
    raise SystemExit('FAIL: 找不到 kStepTable')
types = re.findall(r'\{\s*"([a-z_]+)"', block.group(1))
steps_dir = root / 'docs/execute/05-任务层与序列/steps'
missing = [name for name in types if not (steps_dir / f'{name}.md').is_file()]
extra = [path.stem for path in steps_dir.glob('*.md') if path.stem not in types]
if missing or extra:
    raise SystemExit(f'FAIL: 步骤文档与 kStepTable 不一致; missing={missing}, extra={extra}')
print(f'OK: {len(types)} 个步骤类型文档与 kStepTable 一致')
PY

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
