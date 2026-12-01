#!/usr/bin/env bash
# ============================================================================
# 构建入口：固定用系统 Python 配置 CMake，绕开 pixi/conda 的 python3
#
# 为什么需要它：~/.bashrc 把 ~/.pixi/bin 前置到 PATH，CMake 的 FindPython3 会选中
# pixi 的 python3 并把结果写进 build/<包>/CMakeCache.txt 的 _Python3_EXECUTABLE。
# 那个环境没有 catkin_pkg / empy，于是 configure 阶段报
#   ModuleNotFoundError: No module named 'catkin_pkg'
#   ModuleNotFoundError: No module named 'em'
# 表现为「整包编译失败」，且只改 PATH 不删缓存也无效。背景与排查过程见
# docs/bugs/2026-11-22/1434-pixi的python缺少empy导致构建失败.md。
#
# 用法：
#   ./build.sh                                    # 全量构建
#   ./build.sh --packages-select arm_controller   # 任意 colcon 参数原样透传
#   BUILD_PYTHON=/usr/bin/python3.12 ./build.sh   # 指定别的解释器
#
# 注意：--cmake-args 由脚本占用（用来钉住 Python3_EXECUTABLE），不要再传。
# ============================================================================
set -o errexit -o nounset -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

BUILD_PYTHON="${BUILD_PYTHON:-/usr/bin/python3}"

usage() {
  # 打印文件头注释块（第 2 行起，遇到第一行非注释即停，去掉分隔线）
  awk 'NR > 1 { if (/^#/) { sub(/^# ?/, ""); if ($0 !~ /^=+$/) print; next } exit }' "${BASH_SOURCE[0]}"
}

for arg in "$@"; do
  case "$arg" in
    -h|--help)
      usage
      exit 0
      ;;
    --cmake-args|--cmake-args=*)
      echo "[build.sh] 错误：--cmake-args 已被脚本用于 -DPython3_EXECUTABLE=$BUILD_PYTHON，不要再传。" >&2
      exit 2
      ;;
  esac
done

# ---------------------------------------------------------------------------
# 1. 解释器体检：catkin_pkg 供 ament_package_xml，empy(em) 供 rosidl_adapter
# ---------------------------------------------------------------------------
if [ ! -x "$BUILD_PYTHON" ]; then
  echo "[build.sh] 错误：解释器不存在或不可执行：$BUILD_PYTHON" >&2
  exit 1
fi

check_python() {
  "$BUILD_PYTHON" -c 'import catkin_pkg, em' 2>&1
}

if ! python_error="$(check_python)"; then
  echo "[build.sh] 错误：$BUILD_PYTHON 缺少构建依赖（catkin_pkg / empy）" >&2
  printf '%s\n' "$python_error" | tail -n 2 >&2
  echo "[build.sh] 修法：sudo apt install python3-catkin-pkg python3-empy，" >&2
  echo "[build.sh]       或 BUILD_PYTHON=<装了它们的解释器> ./build.sh" >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 2. 把 pixi 从 PATH 摘掉，并让解释器所在目录排在最前（plain `python3` 也命中）
# ---------------------------------------------------------------------------
cleaned_path="$(printf '%s\n' "$PATH" | tr ':' '\n' | grep -v '/\.pixi/' | paste -sd: -)"
export PATH="$(dirname "$BUILD_PYTHON"):$cleaned_path"

if [ -n "${CONDA_PREFIX:-}" ]; then
  echo "[build.sh] 提示：当前 shell 在 conda 环境 $CONDA_PREFIX 里，它的 python3 也可能抢占；" >&2
  echo "[build.sh]       本脚本已用 -DPython3_EXECUTABLE 钉住解释器，但其它工具仍可能走 conda。" >&2
fi

# ---------------------------------------------------------------------------
# 3. ROS 环境：未 source 则补 source；已构建过则带上本工作区的环境
# ---------------------------------------------------------------------------
if [ -z "${ROS_DISTRO:-}" ]; then
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    # ROS 的 setup 脚本引用了未定义变量，nounset 下会直接中断
    set +o nounset
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -o nounset
    echo "[build.sh] 已 source /opt/ros/jazzy/setup.bash"
  else
    echo "[build.sh] 错误：找不到 /opt/ros/jazzy/setup.bash，请先安装 ROS 2 Jazzy。" >&2
    exit 1
  fi
fi

if [ -f install/setup.bash ]; then
  set +o nounset
  # shellcheck disable=SC1091
  source install/setup.bash >/dev/null 2>&1
  set -o nounset
fi

# ---------------------------------------------------------------------------
# 4. 检查历史缓存里记错的解释器：本轮会因 cmake 参数变化自动重新 configure
# ---------------------------------------------------------------------------
stale_count=0
stale_sample=""
for cache in build/*/CMakeCache.txt; do
  [ -f "$cache" ] || continue
  cached_python="$(sed -n 's/^_Python3_EXECUTABLE:INTERNAL=//p' "$cache" | head -n 1)"
  if [ -n "$cached_python" ] && [ "$cached_python" != "$BUILD_PYTHON" ]; then
    stale_count=$((stale_count + 1))
    [ -n "$stale_sample" ] || stale_sample="$cached_python"
  fi
done
if [ "$stale_count" -gt 0 ]; then
  echo "[build.sh] 有 $stale_count 个包的缓存记着 $stale_sample，本轮会重新 configure 改成 $BUILD_PYTHON"
fi

# ---------------------------------------------------------------------------
# 5. 构建
# ---------------------------------------------------------------------------
echo "[build.sh] 解释器：$("$BUILD_PYTHON" -V 2>&1)（$(command -v python3) 指向它）"
echo "[build.sh] colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=$BUILD_PYTHON $*"

status=0
colcon build --symlink-install --cmake-args "-DPython3_EXECUTABLE=$BUILD_PYTHON" "$@" || status=$?

if [ "$status" -eq 0 ]; then
  echo "[build.sh] 完成。新开终端或执行：source install/setup.bash"
else
  echo "[build.sh] 构建失败（exit $status）。若是 Python 相关报错，看 docs/execute/01-环境依赖与构建.md 的常见构建问题。" >&2
fi
exit "$status"
