---
id: O23
title: 构建因 pixi 的 python3 抢占 /usr/bin/python3、缺 empy 而失败
severity: 中
status: 已修
date: 2026-11-22 14:34
commit: —
---

# O23 构建因 pixi 的 python3 抢占 /usr/bin/python3、缺 empy 而失败

> 严重度：中 ｜ 状态：已修 ｜ 日期：2026-11-22 14:34

> 触发场景：`colcon build` 时 shell 的 `PATH` 里 `/home/kangy/.pixi/bin` 排在 `/usr/bin` 之前
> （`~/.bashrc:136` 的 `export PATH="/home/kangy/.pixi/bin:$PATH"`），且本轮有 rosidl 接口包
> 需要重新 configure。本次由 `src/easy_handeye2` 子模块改 `package.xml` 触发
> `easy_handeye2_msgs` 重新跑 CMake。

## 现象

`easy_handeye2_msgs` 在 `rosidl_generate_interfaces` → `rosidl_adapt_interfaces` 阶段直接失败，
同批并行构建的 `arm_controller` / `tasks` / `parameter_identify` 等被 SIGINT 连带中断，
表现为「整包编译失败」：

```
CMake Error at /opt/ros/jazzy/share/rosidl_adapter/cmake/rosidl_adapt_interfaces.cmake:57 (message):
  execute_process(/home/kangy/.pixi/bin/python3 -m rosidl_adapter ... --package-name easy_handeye2_msgs ...)
  returned error code 1:

  File "/opt/ros/jazzy/lib/python3.12/site-packages/rosidl_adapter/resource/__init__.py", line 19, in <module>
    import em
ModuleNotFoundError: No module named 'em'
```

其余 15 个包本身编译通过，日志里只有 `tl_expected`、`setup.py` 的弃用警告，没有任何 C++ 报错。

## 根因

- CMake 的 `FindPython3` 按 `PATH` 顺序取解释器，选中的是 pixi `science` 环境的
  `/home/kangy/.pixi/bin/python3`（3.12.16），并把结果固化进缓存：
  `build/easy_handeye2_msgs/CMakeCache.txt`：
  `_Python3_EXECUTABLE:INTERNAL=/home/kangy/.pixi/bin/python3`、
  `_Python3_INTERPRETER_PROPERTIES:...;/home/kangy/.pixi/envs/science/lib/python3.12/site-packages;...`。
- `rosidl_adapter` 依赖 `empy` 提供的顶层模块 `em`，Ubuntu 侧装在
  `/usr/lib/python3/dist-packages/em.py`（`python3-empy`），pixi 环境里没有这个包。
- 容易误判的点：`robot_msgs`、`mujoco_ros2_control_msgs` 等同样用 rosidl 的包本轮不报错，
  只是因为它们的 CMake 缓存已存在、没有重新 configure；一旦新建包或改动 `package.xml`
  触发重配置，问题就会在任何接口包上复现。
- 只改 `PATH` 而不动缓存也无效：解释器路径已被 `CMakeCache.txt` 记住，必须重新 configure
  或显式覆盖 `Python3_EXECUTABLE`。

## 修复

构建时不使用 pixi 的 bin 目录，并显式指定系统解释器：

```bash
source /opt/ros/jazzy/setup.bash
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v '/\.pixi/' | paste -sd:)
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

一次性根治（若 pixi 只是偶尔使用）可把 `~/.bashrc:136` 由前置改为后置：
`export PATH="$PATH:/home/kangy/.pixi/bin"`，让 ROS 始终命中 `/usr/bin/python3`。

## 验证

- `colcon build --packages-select easy_handeye2_msgs --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`
  → `Finished <<< easy_handeye2_msgs [25.4s]`，`CMakeCache.txt` 中 `_Python3_EXECUTABLE:INTERNAL`
  已变为 `/usr/bin/python3`。
- 随后全量 `colcon build` → `Summary: 16 packages finished [49.2s]`，
  5 个包的 stderr 仅剩 `tl_expected` 弃用与 `setup.py` 弃用警告。
- `grep -rn pixi build/*/CMakeCache.txt` 仅命中改造前的 `easy_handeye2_msgs`，其余包缓存未受影响。

## 补记 2026-12-01：同一问题再次复现，已固化为 `build.sh`

上一次是「按需敲长命令」，只要有人忘了带 `-DPython3_EXECUTABLE`，缓存在下次重配置时
又会被 pixi 抢回去。2026-12-01 全量构建复现，这次首个报错点换成了 `catkin_pkg`：

```
ModuleNotFoundError: No module named 'catkin_pkg'
CMake Error at .../ament_package_xml.cmake:95 (message):
  execute_process(/home/kangy/.pixi/bin/python3 .../package_xml_2_cmake.py .../arm_model/package.xml ...) returned error code 1
```

`grep -h _Python3_EXECUTABLE:INTERNAL build/*/CMakeCache.txt` 显示 12 个包全部记着
`/home/kangy/.pixi/bin/python3`（`arm_model`、`robot_msgs`、`easy_handeye2_msgs`、
`mujoco_ros2_control_msgs`、`mujoco_3d_lidar` 等），`arm_model` 一失败，colcon 把同批
5 个包一起 abort。与上次的区别只是哪个包先撞上、缺的是 `catkin_pkg` 还是 `em`。

**修复**：仓库根加 `build.sh`，把「摘 pixi 路径 + 钉解释器 + 体检依赖」固化成唯一入口：

```bash
./build.sh                                    # = colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
./build.sh --packages-select arm_controller   # 其余参数原样透传
BUILD_PYTHON=/usr/bin/python3.12 ./build.sh   # 换解释器
```

脚本细节：从 `PATH` 删除含 `/.pixi/` 的段、把解释器所在目录排到最前、`import catkin_pkg, em`
不通过就报错退出并给出 `apt install python3-catkin-pkg python3-empy` 提示、扫描
`build/*/CMakeCache.txt` 提示哪些包的缓存会被纠正、`--cmake-args` 被脚本占用后再传会报错。

**验证**：

- 人为把 `build/robot_msgs/CMakeCache.txt` 的 `_Python3_EXECUTABLE:INTERNAL` 改回
  `/home/kangy/.pixi/bin/python3`，再 `./build.sh --packages-select robot_msgs`：
  脚本打印「有 1 个包的缓存记着 /home/kangy/.pixi/bin/python3，本轮会重新 configure」，
  构建成功（`Finished <<< robot_msgs [8.68s]`），缓存已变回 `/usr/bin/python3`。
- `./build.sh` 全量 → `Summary: 18 packages finished [49.6s]`，stderr 只剩
  `tl_expected` 弃用与 `arm_controller` 的未使用变量告警。
