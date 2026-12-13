# 两个源码库移入 third_party

- 日期：2026-12-13 09:55
- 类型：目录调整 / 构建验证

## 变化

- `src/easy_handeye2` → `third_party/easy_handeye2`：保持独立 git 仓库整体移动，
  父仓库的 gitlink 路径随之更新；子仓库的提交历史与本地 `easy_handeye2/package.xml`
  修改保持不变。
- `src/FloBaRoID` → `third_party/FloBaRoID`：整目录原样移动，包含 `.venv`（约 745M）、
  缓存、数据、模型与输出，共约 800M。
- `third_party` 现为统一的 vendored 库目录，与 `BehaviorTree.ROS2`、`figaroh-plus`、
  `libcmaes` 同级平铺。

## 影响与迁移

- ROS 包名与 launch 名不变：`easy_handeye2`、`easy_handeye2_msgs`；`view` 包的
  `exec_depend` 与 `FindPackageShare('easy_handeye2')` 均按包名解析，不受目录位置影响。
- `FloBaRoID` 没有 `package.xml`，不参与 colcon 构建；其 `.venv` 内脚本的 shebang
  指向旧路径，移动后已失效，需要运行时用 uv 在新位置重建。
- 历史文档（ADR、bug、quality 记录）中的旧路径保留为当时事实，不做修改。

## 验证

- `colcon list`：`easy_handeye2` → `third_party/easy_handeye2/easy_handeye2`，
  `easy_handeye2_msgs` → `third_party/easy_handeye2/easy_handeye2_msgs`。
- 清理了 `build/`、`install/` 下两个包的旧产物（原 `CMakeCache.txt` 的
  `CMAKE_HOME_DIRECTORY` 仍指向 `src/easy_handeye2/easy_handeye2_msgs`）。
- `./build.sh`：`Summary: 21 packages finished [2min 22s]`；`ros2 pkg prefix`
  确认两个包均安装到工作区 `install/`。
- `git status`：`FloBaRoID` 的 38 个跟踪文件均显示重命名；`easy_handeye2` 显示
  `Rm`（重命名 + 子仓库保持 dirty）。
- `python3 docs/tools/check_docs.py`：新增条目通过链接与索引检查；脚本仍报 2 个
  既有错误（`docs/adr/2026-12-13/1000-任务层分层重构落地.md` 与
  `docs/changelog/2026-12-13/1000-任务层分层重构.md` 指向已删除的 `TaskLevel.md`），
  与本次移动无关。