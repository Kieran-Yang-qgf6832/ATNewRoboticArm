# mujoco_ros2_control 移入 third_party

- 日期：2026-12-13 15:27
- 类型：目录调整 / 构建验证

## 变化

- `src/mujoco_ros2_control` → `third_party/mujoco_ros2_control`：保持独立 git 仓库整体移动，
  父仓库改为 gitlink（160000）跟踪新路径。
- 子仓库内项目自有的吸盘插件定制（`suction_plugin` 及配套仿真钩子）先提交为
  `b759a02 Add simulated suction gripper plugin and simulation hooks`，仅本地 main，未推送上游。
- `third_party` 保持统一的 vendored 库目录，与 `BehaviorTree.ROS2`、`easy_handeye2`、
  `figaroh-plus`、`libcmaes`、`FloBaRoID` 同级平铺。
- README 第三方库列表的 `mujoco_ros2_control` 上游链接由 `dfki-ric` 修正为实际的 `ros-controls`。
- 构建文档同步：`docs/execute/01` 的路径改为 `third_party/mujoco_ros2_control`，
  全量构建包数由过期的 21 更正为 20。

## 影响与迁移

- ROS 包名与 launch 名不变：`mujoco_ros2_control`、`mujoco_ros2_control_msgs`、
  `mujoco_ros2_control_plugins`、`mujoco_ros2_control_demos`、`mujoco_ros2_control_tests`、
  `mujoco_3d_lidar`；依赖按包名解析，不受目录位置影响。
- `build.sh` 不变：colcon 仍从仓库根递归发现 `third_party` 下的包。
- 本次不新增 `.gitmodules`：子仓库的本地提交只存在于当前机器，克隆父仓库后
  `third_party/mujoco_ros2_control` 为空，需要手工恢复；与现有 4 个 third_party gitlink
  的现状一致。
- 历史文档（ADR、bug、quality 记录）中的旧路径保留为当时事实，不做修改。

## 验证

- `colcon list`：6 个 mujoco 包均位于 `third_party/mujoco_ros2_control/...`，全工作区共 20 个包。
- `./build.sh`：`Summary: 20 packages finished [2min 27s]`。
- `ros2 pkg prefix`：6 个包均解析到工作区 `install/<包名>`。
- `git ls-files -s third_party/mujoco_ros2_control`：160000 gitlink，指向 `b759a02`。
- `python3 docs/tools/check_docs.py`：本次新增/修改条目通过；脚本仍报 2 个既有错误
  （`docs/adr/2026-12-13/1000-任务层分层重构落地.md` 与
  `docs/changelog/2026-12-13/1000-任务层分层重构.md` 指向已删除的 `TaskLevel.md`），
  与本次移动无关。