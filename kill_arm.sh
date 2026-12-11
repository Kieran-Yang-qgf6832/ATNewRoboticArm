#!/usr/bin/env bash
# kill_arm.sh — 终止本工作区的机械臂相关进程，释放仿真 / 任务 / 视觉链路的占用。
#
# 终止范围（仅当前用户）：
#   1. 本工作区内的进程：可执行文件位于工作区（install/、build/、.venv/ 等），
#      或 python / uv 启动的脚本位于工作区（含源码树里直接启动的视觉 UI）；
#   2. 通用节点：rviz2、robot_state_publisher、static_transform_publisher、
#      joint_state_publisher_gui、realsense2_camera_node、realsense-viewer、
#      rqt_calibrator / rqt_image_view、controller_manager spawner；
#   3. rosbag 录制/回放，以及本工作区包的 ros2 launch / ros2 run 父进程。
# 编辑器语言服务（pylsp / pyright / pylance 等）按工作区目录误匹配时会被跳过；
# 脚本自身及其父进程链（启动它的终端 / 工具）不在终止范围内。
#
# 流程：SIGINT → 等 3 秒 → 残留进程 SIGKILL → 复查。
# 实机保护：检测到本工作区实机驱动（ros2_control_node 加载 ros2_controller_real*.yaml）
#   时默认拒绝，需显式 --force。本固件无指令看门狗，杀掉上位机不会让 MCU 自动停机。
#
# 用法：./kill_arm.sh [--force] [--dry-run]
# 退出码：0 环境已清空；1 仍有残留；2 参数错误或被实机保护拦截。

set -uo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
PROJECT_ROOT="$SCRIPT_DIR"
INSTALL_DIR="$PROJECT_ROOT/install"
CURRENT_UID=$(id -u)
GRACE_SECONDS=3
KILL_WAIT_SECONDS=2

FORCE=0
DRY_RUN=0

usage() {
    cat <<'EOF'
用法：./kill_arm.sh [--force] [--dry-run]

  --force, -f     允许终止实机驱动（ros2_control_node 加载 real 配置）
  --dry-run, -n   只列出将被终止的进程，不发送信号
  --help, -h      显示本帮助

只处理当前用户的进程。退出码：0 环境已清空；1 仍有残留；2 被实机保护拦截或参数错误。
EOF
}

while (($#)); do
    case "$1" in
        -f | --force) FORCE=1 ;;
        -n | --dry-run) DRY_RUN=1 ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "未知参数：$1" >&2
            usage >&2
            exit 2
            ;;
    esac
    shift
done

proc_uid() { stat -c %u "/proc/$1" 2>/dev/null || true; }
proc_exe() { readlink -f "/proc/$1/exe" 2>/dev/null || true; }
proc_cmd() { tr '\0' ' ' <"/proc/$1/cmdline" 2>/dev/null || true; }
proc_cwd() { readlink -f "/proc/$1/cwd" 2>/dev/null || true; }
proc_arg1() {
    local -a argv=()
    mapfile -d '' -t argv <"/proc/$1/cmdline" 2>/dev/null || return 1
    printf '%s' "${argv[1]:-}"
}
proc_ppid() {
    local stat rest
    stat=$(cat "/proc/$1/stat" 2>/dev/null) || return 1
    [[ "$stat" == *") "* ]] || return 1
    rest=${stat##*) }
    # shellcheck disable=SC2086
    set -- $rest
    printf '%s' "${2:-}"
}

# 跳过脚本自身和整条父进程链（启动它的终端、ROS launch 或工具），避免误杀。
declare -A SKIP_PIDS=()
_skip_pid=$$
while [[ -n "$_skip_pid" && "$_skip_pid" != "1" ]]; do
    SKIP_PIDS[$_skip_pid]=1
    _skip_pid=$(proc_ppid "$_skip_pid") || break
done
is_under_project() {
    local path=$1
    [[ -n "$path" && ("$path" == "$PROJECT_ROOT" || "$path" == "$PROJECT_ROOT"/*) ]]
}

is_python_like() {
    case "${1##*/}" in
        python | python[0-9]* | pypy | pypy[0-9]* | uv) return 0 ;;
    esac
    return 1
}

# 编辑器语言服务常以 python 解释器工作区为 cwd 运行，不属于本项目的链路。
is_ide_tooling() {
    case "$1" in
        *pylsp* | *jedi-language-server* | *jedi_language_server* | \
            *pyright-langserver* | *pylance* | *"ruff server"* | \
            *ipykernel_launcher* | *jupyter*)
            return 0
            ;;
    esac
    return 1
}

is_project_proc() {
    local exe=$1 cmd=$2 cwd=$3 arg1=$4
    # 可执行文件本身在工作区内（install/、build/、.venv/ 等）。
    if is_under_project "$exe"; then
        return 0
    fi
    if is_python_like "$exe" && ! is_ide_tooling "$cmd"; then
        # 绝对路径落在工作区：python /abs/path/install/... 或源码脚本。
        [[ "$cmd" == *"$PROJECT_ROOT/"* ]] && return 0
        # 相对路径（如 uv run ... python scripts/sim_vision_ui.py）：cwd 在工作区。
        is_under_project "$cwd" && return 0
    fi
    # bash 包装脚本（view/usb_view/start.sh 等）不在可执行文件路径里体现工作区；
    # 只认 `bash /abs/path/xxx.sh` 的直接运行，避免命中 cmdline 里顺带出现
    # 工作区路径的其它 shell（编辑器任务、构建工具等）。
    case "${exe##*/}" in
        bash | sh | dash | zsh)
            [[ "$arg1" == "$PROJECT_ROOT"/* && "$arg1" == *.sh ]] && return 0
            ;;
    esac
    return 1
}

is_generic_proc() {
    local exe=$1 cmd=$2
    case "${exe##*/}" in
        rviz2 | robot_state_publisher | static_transform_publisher | \
            joint_state_publisher_gui | realsense2_camera_node | realsense-viewer)
            return 0
            ;;
    esac
    if [[ "$cmd" == *"/lib/controller_manager/spawner"* ]]; then
        return 0
    fi
    if [[ "$cmd" == *"/rqt_calibrator"* || "$cmd" == *"/rqt_image_view"* ]]; then
        return 0
    fi
    if [[ "$cmd" == *"ros2 bag record"* || "$cmd" == *"ros2 bag play"* ]]; then
        return 0
    fi
    if [[ "$cmd" =~ ros2[[:space:]]+(launch|run)[[:space:]]+(launch_pack|tasks|view|arm_base_motion|arm_servo_demo|r1_block_pick|parameter_identify|easy_handeye2|mujoco_ros2_control)([[:space:]]|$) ]]; then
        return 0
    fi
    return 1
}

is_real_driver() {
    local exe=$1 cmd=$2
    [[ "${exe##*/}" == "ros2_control_node" ]] || return 1
    # 本工作区 install 下的 ros2_control_node 来自 mujoco_ros2_control，是仿真。
    [[ "$exe" == "$INSTALL_DIR"/* ]] && return 1
    # 实机链路在 controller_manager 的系统节点里加载 ros2_controller_real*.yaml。
    [[ "$cmd" == *"ros2_controller_real"* ]] && return 0
    # 其它工作区的 MuJoCo 仿真不算实机。
    [[ "$cmd" == *"mujoco"* ]] && return 1
    # 无法确认来源时按实机处理，避免误杀运动中的真机。
    return 0
}

collect_matches() {
    local proc pid exe cmd cwd arg1
    for proc in /proc/[0-9]*; do
        pid=${proc#/proc/}
        [[ "$pid" == "$$" || "$pid" == "$BASHPID" ]] && continue
        [[ -n "${SKIP_PIDS[$pid]:-}" ]] && continue
        [[ "$(proc_uid "$pid")" == "$CURRENT_UID" ]] || continue
        exe=$(proc_exe "$pid")
        cmd=$(proc_cmd "$pid")
        [[ -z "$exe" && -z "$cmd" ]] && continue
        cwd=$(proc_cwd "$pid")
        arg1=""
        case "${exe##*/}" in
            bash | sh | dash | zsh) arg1=$(proc_arg1 "$pid") ;;
        esac
        if is_project_proc "$exe" "$cmd" "$cwd" "$arg1" || \
            is_generic_proc "$exe" "$cmd" || is_real_driver "$exe" "$cmd"; then
            printf '%s\t%s\t%s\n' "$pid" "${exe##*/}" "$cmd"
        fi
    done
}

find_real_drivers() {
    local proc pid exe cmd
    for proc in /proc/[0-9]*; do
        pid=${proc#/proc/}
        [[ "$pid" == "$$" || "$pid" == "$BASHPID" ]] && continue
        [[ -n "${SKIP_PIDS[$pid]:-}" ]] && continue
        [[ "$(proc_uid "$pid")" == "$CURRENT_UID" ]] || continue
        exe=$(proc_exe "$pid")
        cmd=$(proc_cmd "$pid")
        if is_real_driver "$exe" "$cmd"; then
            printf '%s\t%s\t%s\n' "$pid" "${exe##*/}" "$cmd"
        fi
    done
}

print_matches() {
    local pid name cmd
    while IFS=$'\t' read -r pid name cmd; do
        cmd=${cmd//$'\n'/ }
        cmd=${cmd//$'\r'/ }
        cmd=${cmd//$'\t'/ }
        printf '  %-7s %-26s %s\n' "$pid" "$name" "${cmd:0:150}"
    done
}

mapfile -t matches < <(collect_matches)
if ((${#matches[@]} == 0)); then
    echo "未发现机械臂相关进程。"
    exit 0
fi

echo "工作区：$SCRIPT_DIR"
echo "发现 ${#matches[@]} 个机械臂相关进程（仅当前用户）："
printf '%s\n' "${matches[@]}" | print_matches

mapfile -t real_drivers < <(find_real_drivers)
if ((${#real_drivers[@]} > 0)); then
    echo "检测到实机驱动在运行："
    printf '%s\n' "${real_drivers[@]}" | print_matches
    if ((!FORCE)); then
        echo "实机固件无指令看门狗，终止上位机不会让 MCU 自动停机。" >&2
        echo "确认安全后追加 --force 再执行；当前未发送任何信号。" >&2
        exit 2
    fi
    echo "已指定 --force，继续终止。"
fi

if ((DRY_RUN)); then
    echo "dry-run：未发送任何信号。"
    exit 0
fi

mapfile -t pids < <(printf '%s\n' "${matches[@]}" | cut -f1)
for pid in "${pids[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
done
echo "已发送 SIGINT，等待 ${GRACE_SECONDS} 秒..."

deadline=$((SECONDS + GRACE_SECONDS))
while :; do
    mapfile -t remaining < <(collect_matches)
    ((${#remaining[@]} == 0)) && break
    ((SECONDS >= deadline)) && break
    sleep 0.2
done

if ((${#remaining[@]} > 0)); then
    echo "以下进程未在 ${GRACE_SECONDS} 秒内退出，发送 SIGKILL："
    printf '%s\n' "${remaining[@]}" | print_matches
    mapfile -t remaining_pids < <(printf '%s\n' "${remaining[@]}" | cut -f1)
    for pid in "${remaining_pids[@]}"; do
        kill -KILL "$pid" 2>/dev/null || true
    done

    deadline=$((SECONDS + KILL_WAIT_SECONDS))
    while :; do
        mapfile -t survivors < <(collect_matches)
        ((${#survivors[@]} == 0)) && break
        ((SECONDS >= deadline)) && break
        sleep 0.1
    done
fi

mapfile -t survivors < <(collect_matches)
if ((${#survivors[@]} == 0)); then
    echo "环境已清空。"
    exit 0
fi

echo "仍有 ${#survivors[@]} 个进程存活：" >&2
printf '%s\n' "${survivors[@]}" | print_matches >&2
exit 1
