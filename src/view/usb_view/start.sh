#!/usr/bin/env bash
# 一键启动：默认 MuJoCo 仿真 + 场景内双目相机实时检测。
# --real 切换实机双目检测；--headless 切换无界面 JSONL 模式。
set -uo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PYTHON="$PROJECT_ROOT/.venv/bin/python"
LOG_DIR="$PROJECT_ROOT/outputs"
LOG_FILE="$LOG_DIR/start.log"
LOCK_FILE="$LOG_DIR/start.lock"

HEADLESS=0
REAL=0
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --headless) HEADLESS=1 ;;
        --real) REAL=1 ;;
        *) ARGS+=("$arg") ;;
    esac
done

if [ "$REAL" -eq 1 ]; then
    ENTRY="$PROJECT_ROOT/scripts/real_vision_ui.py"
elif [ "$HEADLESS" -eq 1 ]; then
    ENTRY="$PROJECT_ROOT/scripts/vision_ui.py"
else
    ENTRY="$PROJECT_ROOT/scripts/sim_vision_ui.py"
fi

notify_error() {
    local message="$1"
    echo "[start.sh] $message" >&2
    if [ -n "${DISPLAY:-}" ] && command -v zenity >/dev/null 2>&1; then
        zenity --error --title="usb_view 启动失败" --text="$message" --no-markup 2>/dev/null || true
    fi
    exit 1
}

mkdir -p "$LOG_DIR"

if [ "$HEADLESS" -eq 0 ] && [ -z "${DISPLAY:-}" ]; then
    notify_error "未检测到图形显示（DISPLAY 为空），无法打开 MuJoCo/OpenCV 窗口。"
fi

if [ ! -x "$PYTHON" ]; then
    notify_error "找不到可用的 Python 解释器：$PYTHON（需要复用系统环境的 .venv）。"
fi

if ! "$PYTHON" -c "import mujoco, cv2" >/dev/null 2>&1; then
    notify_error "依赖校验失败：$PYTHON 无法导入 mujoco 或 opencv-python。"
fi

# 防重复启动：上一个实例退出后锁自动释放。
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
    echo "[start.sh] 已有实例在运行，退出。" >&2
    if command -v zenity >/dev/null 2>&1; then
        zenity --warning --title="usb_view" --text="仿真与相机检测已在运行，请先关闭已有窗口。" --no-markup 2>/dev/null || true
    fi
    exit 0
fi

cd "$PROJECT_ROOT"
if [ "$HEADLESS" -eq 1 ]; then
    # headless: stdout 保持纯 JSONL 透传, stderr 同时写入日志并显示。
    : > "$LOG_FILE"
    "$PYTHON" "$ENTRY" --headless "${ARGS[@]+"${ARGS[@]}"}" 2> >(tee -a "$LOG_FILE" >&2)
    status=$?
elif [ "$REAL" -eq 1 ]; then
    "$PYTHON" "$ENTRY" "${ARGS[@]+"${ARGS[@]}"}" 2>&1 | tee "$LOG_FILE"
    status=${PIPESTATUS[0]}
else
    "$PYTHON" "$ENTRY" --run "${ARGS[@]+"${ARGS[@]}"}" 2>&1 | tee "$LOG_FILE"
    status=${PIPESTATUS[0]}
fi

# 正常运行退出与手动终止（Ctrl+C / 关闭终端）不弹错误框。
if [ "$status" -ne 0 ] && [ "$status" -ne 129 ] && [ "$status" -ne 130 ] && [ "$status" -ne 143 ]; then
    notify_error "仿真/实机检测进程异常退出（code=$status），日志：$LOG_FILE"
fi
