# 删除 arm_servo_demo 演示包

- 日期：2026-12-13 15:04
- 类型：删除 / 目录调整

## 变化

- 删除 `src/arm_servo_demo`：伺服模式演示包，包含虚拟球水平圆周运动、末端速度伺服跟随及键盘控制试验（`servo_track_demo`、`servo_track_test`、`ball_keyboard`）。
- `kill_arm.sh` 进程清理白名单同步移除 `arm_servo_demo`。
- 清理 `build/arm_servo_demo` 与 `install/arm_servo_demo` 构建残留。

## 影响与迁移

- 该包为演示/试验包：不在根 `README.md` 软件包清单与 `docs/execute/` 运行指南中，无其它包依赖它。
- 删除后 `ros2 launch arm_servo_demo ...` 与 `ros2 run arm_servo_demo ...` 不再可用；正式仿真、实机与任务链路不受影响。
- 历史质量记录（`docs/quality/2026-11-28`、`2026-11-29`）中对该包的引用保留为当时事实，不做修改。

## 验证

- `colcon list` 不再包含 `arm_servo_demo`；`build/`、`install/` 下旧产物已清理。
- `bash -n kill_arm.sh`：语法通过。
- `./build.sh`：`Summary: 20 packages finished [6.88s]`（包数由 21 减为 20）；stderr 仅既有告警（`mujoco_3d_lidar` 安装插件到 `/opt` 权限不足、`mujoco_ros2_control` 的 setuptools 弃用提示），与本次删除无关。
- `python3 docs/tools/check_docs.py`：新增条目通过链接与索引检查；仍报 2 个既有错误（`TaskLevel.md` 链接失效），与本次删除无关。