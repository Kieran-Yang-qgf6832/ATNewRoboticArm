# 变更：kill_arm.sh 覆盖全部项目进程

- 日期：2026-12-10 19:13
- 类型：功能 / 修复
- 相关：[kill_arm](../../execute/07-离线工具与排错/tools/kill_arm.md)

## 背景

原脚本只按 `install/` 路径和固定节点名匹配，源码树里直接启动的视觉 UI（例如
`cd src/view/usb_view && uv run ... python scripts/sim_vision_ui.py`）既不经过
`install/`，进程名也是 `uv` / `python`，清理时会漏掉；同时 `uv` 与 python 子进程
都需要终止，否则相机与 MuJoCo 窗口继续占用资源。

## 变更

- 匹配范围扩展到整个工作区：
  - 可执行文件位于工作区任意目录（`install/`、`build/`、`.venv/` 等）；
  - `python` / `uv` 进程的 cmdline 含工作区绝对路径，或 cwd 在工作区内
    （覆盖 `scripts/xxx.py` 相对路径启动与 `uv run` 父进程）；
  - `bash /abs/path/*.sh` 直接运行工作区脚本的包装进程（如 `usb_view/start.sh`）。
- 通用节点补充 `realsense-viewer`、`rqt_calibrator`、`rqt_image_view`。
- 新增保护：
  - 跳过脚本自身与整条父进程链，避免误杀启动它的终端 / launch；
  - 跳过编辑器语言服务（`pylsp`、`pyright`、`pylance`、Jupyter 内核等），即使
    cwd 在工作区；
  - shell 包装只认 argv[1] 为工作区内 `.sh` 的情况，cmdline 里顺带出现工作区
    路径的其它 shell 不再误命中。

## 影响与迁移

- 用法与退出码不变：`./kill_arm.sh [--force] [--dry-run]`。
- 视觉 UI 由 `uv run` 启动时，`uv` 父进程与 python 子进程都会被终止。
- 实机保护逻辑不变（`ros2_control_node` 加载 `ros2_controller_real*.yaml` 需 `--force`）。

## 验证

- 匹配函数用例：源码树相对/绝对路径、`uv` 父进程、项目外 python、
  `install` 内可执行、`bash -c` 工具包装、`start.sh`、`pylsp`、`ros2 launch view`
  等 12 条用例全部符合预期。
- 在 `src/view/usb_view` 下用 `setsid nohup python3 -c ...` 构造进程：
  `--dry-run` 只列出该进程（不再误列编辑器包装 shell）；实跑 SIGINT 后清空，
  退出码 0。

## 相关链接

- `kill_arm.sh`
- `docs/execute/07-离线工具与排错/tools/kill_arm.md`
