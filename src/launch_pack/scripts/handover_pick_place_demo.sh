#!/usr/bin/env bash
# 六轴交接区抓取-搬运-堆叠一键演示：
#   1) 后台启动 MuJoCo 控制器与 usb_stereo 检测；
#   2) 前台运行 task_runner，终端直接进入 1/2/q 交互。
# 之所以不把 task_runner 放进 ros2 launch，是因为 ros2 launch 的 stdin 转发
# 在非交互环境下不可靠；本脚本把 task_runner 留在当前终端，交互始终可用。
#
# 用法：
#   ros2 run launch_pack handover_pick_place_demo
#   HEADLESS=false ros2 run launch_pack handover_pick_place_demo   # 打开 MuJoCo 窗口
#   HEADLESS=false VISION_DISPLAY=true ros2 run launch_pack handover_pick_place_demo
#                                                              # 同时打开检测预览窗口

set -u

arm_model_prefix="$(ros2 pkg prefix arm_model)"
launch_pack_prefix="$(ros2 pkg prefix launch_pack)"
tasks_prefix="$(ros2 pkg prefix tasks)"
view_prefix="$(ros2 pkg prefix view)"

model_dir="${arm_model_prefix}/share/arm_model/model"
scene="${model_dir}/scene_vision_stereo_grasp.xml"
urdf="${model_dir}/robotic_arm_sim_pregrasp.urdf"
overlay="${launch_pack_prefix}/share/launch_pack/config/ros2_controller_vision_grasp_6dof.yaml"
tasks_config="${tasks_prefix}/share/tasks/config/tasks.yaml"

headless="${HEADLESS:-false}"
vision_display="${VISION_DISPLAY:-false}"
stamp="$(date +%Y%m%d_%H%M%S)"
log_dir="${HOME}/.ros/log/handover_pick_place_${stamp}"
mkdir -p "${log_dir}"

sim_pid=""
view_pid=""

cleanup() {
  trap - EXIT INT TERM
  if [[ -n "${view_pid}" ]]; then
    kill -TERM -- "-${view_pid}" 2>/dev/null || kill -TERM "${view_pid}" 2>/dev/null || true
  fi
  if [[ -n "${sim_pid}" ]]; then
    kill -TERM -- "-${sim_pid}" 2>/dev/null || kill -TERM "${sim_pid}" 2>/dev/null || true
  fi
  # ros2 launch 被 SIGINT 后个别子进程会脱离进程组，按本仓库安装路径兜底清理。
  pkill -TERM -f 'install/view/lib/view/usb_stereo_detector' 2>/dev/null || true
  pkill -TERM -f 'install/view/lib/view/camera_tf_broadcaster' 2>/dev/null || true
  pkill -TERM -f 'install/mujoco_ros2_control/lib/mujoco_ros2_control/ros2_control_node' 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[handover-demo] 日志目录：${log_dir}"
echo "[handover-demo] 启动仿真与视觉（headless=${headless}, vision_display=${vision_display}）..."

setsid ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:="${headless}" show_rviz:=false record_bag:=true \
  urdf_path:="${urdf}" mujoco_model:="${scene}" controller_overlay:="${overlay}" \
  > "${log_dir}/sim.log" 2>&1 &
sim_pid=$!

setsid ros2 launch view view_sim.launch.py \
  detector:=usb_stereo scene_path:="${scene}" display:="${vision_display}" \
  > "${log_dir}/view.log" 2>&1 &
view_pid=$!

echo "[handover-demo] 等待控制器 /arm_controller 就绪..."
ready="false"
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q '/arm_controller/set_parameters'; then
    ready="true"
    break
  fi
  sleep 1
done
if [[ "${ready}" != "true" ]]; then
  echo "[handover-demo] 控制器 90 s 内未就绪，请查看 ${log_dir}/sim.log" >&2
  exit 1
fi

echo "[handover-demo] 控制器就绪。终端输入 1=大地块，2=天空块，q=退出。"
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tasks_config:="${tasks_config}" \
  -p task_sequence:=handover_pick_place \
  -p exit_when_idle:=true \
  -p tool_axis:=minus_z \
  -p box_move_tool_axis:=true
