# usb_stereo

## 用途

`view/view/usb_stereo/` 下的双目检测器，由 `view/usb_view/` 整包复制件提供识别算法。
订阅左右两路 RGB 图像，**同一次识别**发布四路 `robot_msgs/TargetFace`
与同名 TF：`target_face_big`、`target_face_big_top`、`target_face_sky`、
`target_face_ground`；另有第五路 `target_face_stack` 只在堆塔模式发布。
`target_face_big` 按层选面：最底层（含单层）发顶面，其余层发最朝向机械臂基座的
侧面（`big_face_mode:=frontal` 可回退为最正对相机的可见面）；`target_face_big_top`
对同一次选中的大地块**始终**发顶面（`POS_BOX_TOP`、法线 +Z），与层数无关，供堆塔
放置使用；天空块发顶面；绿色区域中心发 `POS_GROUND_CENTER`。前三路
`pose.orientation` 的 +Z 都指向块内，green 的 +Z 指向地面下方（工具 -z 对齐地面
法线）。旧的单路 `target_face` 不再由 usb_stereo 发布（red_quad / r1_block 仍用同名
话题）。发布由 `detection_mode` 参数/服务切换（`all/ground/big_top/idle/handover/stack`）。

## 交接区 / 堆塔双模式

| 模式 | 发布 | 选目标 |
| --- | --- | --- |
| `handover` | 只发 `target_face_big` + `target_face_sky` | 沿用近组优先 + z/y/x 排序；大地块固定 layered（底层顶面、上层朝基座侧面），天空块顶面 |
| `stack` | 只发 `target_face_stack` | 绿色 0.5 m 方形内按 z 降序取塔内最高成员 |

`stack` 的规则：

- 块心落在绿心 `±stack_area_half_size`（默认 0.25 m）内才算塔成员；抓取区的块不算。
- 最高成员是天空块 → `valid=false` + `issues=['stack-full']`（满塔，正常结束）；
  是大地块 → 发它的顶面；没有成员 → 发绿心。
- 大地块层数超过 `stack_max_big_layers`（默认 2）→ `valid=false` +
  `issues=['stack-overflow']`（场景异常，按错误处理）。
- 绿心不可见时回退最近一次有效中心，保留 `ground_center_ttl_s`（默认 2 s）；
  过期发 `no-ground`。
- 多个绿色区域时，取轮廓质心离图像主点 `(cx, cy)` 最近的连通域，只用该区域的
  可见绿色像素反投影；不再取面积最大者。
- 仿真绿板顶面已抬离地面 plane 1 mm；若场景中绿板与地面共面，渲染 z-fighting
  会把一个绿区切成多个连通域，须先修场景几何，不能靠调视觉阈值绕过。

### 天空块高度与 stack 模式识别顺序

- 天空块高度由点云实测 z 给出，不再固定为 0.1 m；只露出上半/下半时实测中点会偏
  约 5 cm，若点云贴地（1% 分位 z ≤ `SKY_HALF + 0.05`）回正到 0.1 m，塔顶天空块
  保留实测高度（约 0.8 m）。
- 只露红面时由 `detect_red_sky()` 找回；旧的 `z <= 0.26 m` 上限已去掉，尺寸
  （0.08–0.30 m）、覆盖率、世界 xy 范围校验保留。
- `stack` 模式绕过 `simple_scene`，先红面找回、再 `column_augment()`；不生成
  单目天空块候选，也不跑 `filter_big_near_sky()`，避免顶层天空块漏检或低位假
  sky 提前删掉塔内大块。
- 同一个天空块被红/蓝半面拆成两个检测时，`suppress_duplicates()` 按 xy 近邻
  合并，并用合并点云的 1%–99% z 中点重估高度。
- 非 `stack` 模式的识别顺序不变；贴地天空块回正后，`handover`/`all` 的高度与
  旧行为一致。

`handover` / `stack` 由 `SetDetectionMode` 服务切换；任务层用 `vision_mode` step
（见 [vision_mode](../05-任务层与序列/steps/vision_mode.md)），旧的 `vision` step 仍负责
`ground/big_top/all/idle` 调试模式。`target_face_big` 在 `handover` 模式下强制
`layered`，`big_face_mode` 只在旧 `all` 模式生效。

## 六轴仿真（低 CPU 模式）

```bash
# 终端 1：仿真（只启动一个检测程序）
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=true show_rviz:=false record_bag:=false \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 2：相机 TF + 双目检测
ros2 launch view view_sim.launch.py detector:=usb_stereo \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 3：大地块可见面验收（baseline 选中的是排序标签 big_0，即上层 body big_1）
ros2 run view check_sim_vision --ros-args \
  -p target_topic:=/target_face_big \
  -p target_kind:=face -p box_center:=[0.5,0.2,0.525] \
  -p box_size:=0.35 -p box_yaw_deg:=0.0 \
  -p allow_single_mode:=true -p samples:=10

# 天空块顶面验收（baseline 选中的是 sky_0）
ros2 run view check_sim_vision --ros-args \
  -p target_topic:=/target_face_sky \
  -p target_kind:=top_face -p box_center:=[0.5,-0.3,0.10] \
  -p box_size:=0.2 -p samples:=10
```

两路是同时发布的，终端 2 不再需要 `target_kind` 切换。选择规则（`base_link`
世界坐标，机械臂 base 在原点、面向 +x、+y 为左侧）：

- 每类独立，先按 `zone_center.x`（默认 0.75）分近/远两组，近组整体排在远组前；
  远组保留，近组某类别为空时才回退到远组；
- 组内先按 z 降序：高差 ≤5cm 视为同一排；
- 同一排内按 y 降序（+y 在左）：左右差 ≤5cm 视为同一列；
- 同排同列按 x 升序：离 base 近的优先；
- 不再使用相机距离或可见像素。

### 相机发布配置

6dof 的 `vision_camera_plugin` 里 `cam_left`/`cam_right` 设置
`publish_depth: false`、`publish_rate: 5.0`：`usb_stereo` 只订阅 color，
`/cam_left/depth`、`/cam_right/depth` 不再存在；5 Hz 与 `detection_rate_hz` 对齐，
避免 15 Hz 渲染后被检测器丢掉 2/3。单目 `vision_camera` 仍按插件级
`camera_publish_rate: 15` 发布 color+depth（red_quad / r1_block 使用）。
需要恢复双目 15 Hz 时，删除这两台相机的 `publish_rate` 覆盖即可。

### 大地块按层选面

`big_face_mode:=layered`（默认）时按选中块自身高度判定层号：

- 层号 `layer = round((z − size_z/2) / size_z)`，`size_z` 为块高（大地块 0.35m）；
- `layer == 0`（最底层，单层块也是 0）→ 发布顶面：面心 = 块心 + `size_z/2`·世界 +Z，
  法线 `(0,0,1)`，`position_source=POS_BOX_TOP`；
- `layer >= 1`（中层/上层）→ 发布侧面：在块局部 ±x/±y 四个水平侧面中，选外法线
  与「面心→base_link 原点」方向夹角最小的一面；即使该面背对相机也按块位姿推算，
  `position_source=POS_DEPTH_CLOUD`；
- 选块顺序不变：先近组、组内 z 降序，所以默认仍先选最上层。两层层柱的上层发侧面，
  三层柱的中层/上层发侧面、最下层发顶面；单层柱发顶面；
- `big_face_mode:=frontal` 回退旧行为：六个面中最正对相机的可见面。

`target_face_big_top` 不受 layered 规则影响：同一帧识别中对 `selected['big']`
直接取块体顶面（face 四元数 +Z 指向箱内），因此中层/上层大地块在
`target_face_big` 下发侧面的同时，`target_face_big_top` 仍发顶面。话题名、
TF 名与 `child_frame_id` 三者一致，参数为 `big_top_child_frame_id` /
`big_top_target_topic`（默认均为 `target_face_big_top`）。

当前相机下 baseline 4+2 选中上层大地块（排序标签 `big_0`，body `big_1`）和
`sky_0`。换布局后先看 `/usb_stereo/detections` 的 `selected` 字段，再填真值。
注意 tf 帧名与话题同名，`check_sim_vision` 的 `target_topic` 必须显式指定，
不能再用默认的 `target_face`。

### 绿色区域中心与检测模式

`usb_view/vision/ground.py` 从同一帧左目图像检测绿色区域中心：

- OpenCV HSV 绿色掩码（默认 `[[[55,105,90],[85,255,180]]]`，`green_ranges` 可覆盖），
  3×3 开/闭滤波；
- 连通域面积需 ≥`ground_min_area_px`（默认 500）；多个绿色区域时取轮廓质心
  离图像主点 `(cx, cy)` 最近的连通域，只用该区域的可见绿色像素；
- 连通域内像素经相机 TF 与地面平面 z=0 反投影，取世界坐标包围盒 1%/99% 中心；
- SGBM 视差只在绿色掩码内做粗校验（误差 >0.30 m 才判无效，有效样本 <5 跳过）；
- 发布 `target_face_ground`：`valid=true`、`mode=SINGLE`、
  `position_source=POS_GROUND_CENTER`（4）、`has_box=false`、TF 同名；
  无绿色区域时发 `valid=false`；绿心不可见时 `stack` 模式用
  `ground_center_ttl_s` 内的缓存中心；
- `stack` 模式另发 `target_face_stack`：塔区为空时同绿心；有塔成员时发最高
  大地块顶面（`POS_BOX_TOP`、`has_box=true`）；最高是天空块时发
  `valid=false` + `stack-full`。

检测模式参数/服务：

- `detection_mode`（默认 `all`）：初始模式；`all` 四路都发，`ground` 只发绿心，
  `big_top` 只发大地块顶面，`idle` 全部 invalid；`handover` 只发 big + sky，
  `stack` 只发 `target_face_stack`；
- 服务 `~/set_detection_mode`（默认 `/usb_stereo_detector/set_detection_mode`）；
  请求 `mode` 为 `all/ground/big_top/idle/handover/stack`，响应 `success/message`；
- 模式主要控制发布；`all/ground/big_top/idle/handover` 不改变红蓝识别算法，
  与既有场景行为一致。`stack` 例外：它会绕过 `simple_scene`、优先红面找回、
  跳过单目兜底与 `filter_big_near_sky()`（见上节），以保证塔顶天空块能被检出。

进程管理：同一时刻只允许一个检测器；结束按顺序 Ctrl-C 终端 2、终端 1，确认
`ps -eo pid,args | grep usb_stereo_detector` 无残留。检测循环只保留左右目最新帧，
5 Hz 定时器取当前最新一对处理；处理慢时中间帧直接丢弃，不再排队。低 CPU 默认
5 Hz / 48 视差 / 7 窗口 / 单线程 BLAS+OMP，检测节点内 `cv2.setNumThreads(1)`；
实测 `recognize` 约 70~85 ms、`process_ms` 约 75~95 ms，`handover_pick_place_demo`
稳定段 CPU 约 49%。

### 仿真双目标定文件

`view_sim.launch.py` 默认把 `usb_calibration_file` 指向
`$(ros2 pkg prefix view)/share/view/config/usb_stereo/stereo_calibration_sim.json`。
该文件由 `generate_stereo_scenes.py` 从场景相机参数直接生成：800×462、
f=231、主点 `(400,231)`、基线 0.06m、零畸变、`R=I`、`T=[-0.06,0,0]`，
与 CameraInfo+TF 路径等价，用来提前走通实机同款 `calibration_file` 分支。

- 重新生成场景时标定文件一起更新：
  `python3 src/view/scripts/generate_stereo_scenes.py --out-dir src/arm_model/model`
- 想退回 CameraInfo+TF：launch 加 `usb_calibration_file:=`
- 换真实标定：`usb_calibration_file:=/abs/stereo_calibration.json`，文件里的
  `image_size` 必须与图像分辨率一致
- 检测节点日志出现 `已加载双目标定: ...` 才表示走了文件分支

## 10 场景矩阵与批量验收

场景文件：`src/arm_model/model/scene_vision_stereo*.xml`，真值：
`src/arm_model/model/stereo_truth/*.json`。交接区中心 `(0.75,0,0)`，机械臂 base 在原点，
双目相机在 `(-0.06,0.30,0.15)`，朝 `(0.75,0,0.41)` 看（yaw≈-20.3°、pitch≈16.8°），
基线 0.06m；近侧三块按可见面完整入镜，天空块顶面和大地块柱顶面不可见。

> 专用“后抓前放”场景 `scene_vision_stereo_pick_back_place_front.xml` 只要求
> 前方块入镜，不参与本节的近/远场景矩阵与批量验收；运行与验收见
> [六轴后抓前放场景](../六轴后抓前放场景.md)。

布局为近/远两侧分组：4+2 每侧一个 2 层大地块柱 + 一个天空块；天空块独立成堆、
每堆最多 2 层；其余 case 保持块数，按每柱最多 3 层自动分柱并均分两侧。
`place_blocks_near_far` 只服务六轴场景，原 `place_blocks` 仍供 `usb_view`
独立项目使用。

```bash
# 重新生成场景（改数量/位姿后必须重跑）
python3 src/view/scripts/generate_stereo_scenes.py --out-dir src/arm_model/model

# 离线批量验收：识别 + 5D tool_axis IK + MuJoCo 连杆碰撞
python3 src/view/scripts/check_stereo_scenes.py \
  --report src/view/out/stereo_scenes_report_5d.json

# 生成 Markdown 摘要
python3 src/view/scripts/summarize_stereo_report.py
```

10 个 case：baseline 4+2、offset10、yaw15、yaw_offset、stack_offset、few 2+1、
mid 6+3、many 10+5、sky_edge、three_layers。

> 下表与本节 ROS 复核是旧相机 `(0.10,-0.70,0.40)` 的结果；2026-12-10 21:20
> 相机重定位后未重跑整张矩阵。新相机 baseline 的可见性与识别结果见
> `docs/adr/2026-12-10/2120-六轴双目相机近侧低位重定位.md`。

旧相机矩阵最终结果：

| case | 召回 | 位置均值 | yaw 均值 | 近侧 5D | 结论 |
| --- | ---: | ---: | ---: | ---: | --- |
| baseline | 100% | 4.2mm | 5.1° | 0/3 | FAIL（抓取） |
| offset10 | 100% | 6.3mm | 3.6° | 0/3 | 视觉 PASS / 抓取 FAIL |
| yaw15 | 100% | 9.9mm | 3.3° | 0/3 | 视觉 PASS / 抓取 FAIL |
| yaw_offset | 100% | 10.1mm | 4.5° | 0/3 | 视觉 PASS / 抓取 FAIL |
| stack_offset | 100% | 8.3mm | 4.0° | 0/3 | 视觉 PASS / 抓取 FAIL |
| few 2+1 | 100% | 3.1mm | 5.0° | 0/2 | 视觉 PASS / 抓取 FAIL |
| three_layers 6+2 | 100% | 6.6mm | 4.3° | 0/4 | 视觉 PASS / 抓取 FAIL |
| mid 6+3 | 78% | 8.1mm | 7.0° | 0/5 | FAIL（视觉+抓取） |
| many 10+5 | 53% | 22.3mm | 7.7° | 0/8 | FAIL（视觉+抓取） |
| sky_edge 4+3 | 71% | 25.6mm | 9.5° | 0/4 | FAIL（视觉+抓取） |

修正后的 5D 检查把目标块自身也计入 link1~link5 碰撞（只允许 link6 工具接触），
baseline 近侧目前 **0/3**：body `big_1` 顶面、body `big_0` 下层 `+x` 侧面、
`sky_0` `+x` 侧面的 IK 解都出现 link3~link5 与目标块穿插。远侧块同样不通过。
`mid`/`many`/`sky_edge` 的识别失败仍是密集、错位、贴边堆叠下的块间遮挡。

旧相机 ROS baseline 复核：天空块顶面 5.02mm / 0° PASS；大块可见面 FAIL，原因是
`check_sim_vision` 锁定的面标签与检测器“最正对相机面”不一致（观测箱心
3.65mm、边长正确），属于检查工具的面选择残留问题。完整明细见
`src/view/out/stereo_scenes_report_5d.md`，决策与取舍见
`docs/adr/2026-12-10/1418-六轴近远侧场景与5D抓取验收.md`；
相机重定位见
`docs/adr/2026-12-10/2120-六轴双目相机近侧低位重定位.md`；
更早的侧上方重定位见
`docs/adr/2026-12-09/1930-六轴双目相机侧上方重定位.md`。

## 交接区抓块演示（六轴）

### 当前结论

修正 5D 检查后，**交接区近侧抓块目前不能成功执行**：`big_1` 顶面等位姿的
5D IK 位置可达，但机械臂 `link3`~`link5` 与目标块穿插。`handover_grasp_probe`
已改为视觉驱动：粗定位后由 `box_move` 读取 `target_face_big`，按臂型
`tool_axis` 自动对齐目标面 +Z；当前通常在 `box_move` 预检处被拒绝，是
**预期失败**的诊断序列，不是成功抓块演示。

### 运行方式

```bash
# 终端 1：六轴仿真
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=false show_rviz:=false record_bag:=false \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 2：相机 TF + usb_stereo 检测
# display:=true 会打开 usb_stereo left/right 预览（左图叠加 big_N/sky_N 标签）；
# 无图形环境或只跑检测时传 display:=false。
ros2 launch view view_sim.launch.py detector:=usb_stereo display:=true \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 3：等控制器 active 后运行视觉抓块探针
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tool_axis:=minus_z \
  -p task_sequence:=handover_grasp_probe \
  -p exit_when_idle:=true
```

启动后至少等 20~25 s；终端 3 过早启动会报
`service /arm_controller/set_parameters is unavailable`。手动 `ros2 run` 必须
显式给 `tool_axis`，且要与 6dof profile 的 `minus_z` 一致。预期现象、判据和
修复方向见 [handover_grasp_probe](../05-任务层与序列/sequences/handover_grasp_probe.md)；
wide 限位 + 无碰撞的到位验收见
[handover_collision_pose](../05-任务层与序列/sequences/handover_collision_pose.md)。

### 原 `box_move_demo` 为什么不能直接用

- 六轴 `box_move_demo` 仍受
  [O18](../../bugs/2026-11-14/1730-模型更新后目标点未重测.md) 影响，预检会拒绝；
- `box_move_demo` 的 `box_move.frame` 默认是 `target_face`，而 `usb_stereo`
  只发 `target_face_big`/`target_face_sky`；`handover_grasp_probe` 已改为
  显式写 `frame: target_face_big`；
- 检测器 `layered` 模式对上层块发最朝向基座的侧面（baseline 上层块仍是 `-x` 面），
  该面 5D IK 不收敛；可抓侧面/顶面的 IK 解又与目标块穿插。这是当前探针失败的主因。

### 先做离线可行性检查

```bash
python3 src/view/scripts/check_stereo_scenes.py \
  --case 'scene_vision_stereo.json' \
  --report /tmp/stereo_baseline.json
```

报告里 `stats.target_collision > 0` 即表示该块所有 5D IK 成功解都被目标块
碰撞拒绝。只有 `graspable=true` 的块才值得进入任务层演示。

## 实机

两路相机话题与光学帧 TF 由外部相机驱动提供，`view` 不采集 USB 相机：

```bash
ros2 launch view view.launch.py detector:=usb_stereo \
  left_color_topic:=/cam_left/color right_color_topic:=/cam_right/color \
  left_info_topic:=/cam_left/camera_info right_info_topic:=/cam_right/camera_info \
  left_optical_frame:=cam_left_optical_frame \
  right_optical_frame:=cam_right_optical_frame \
  usb_calibration_file:=/abs/stereo_calibration.json
```

`usb_calibration_file` 留空时按 CameraInfo+TF 推导无畸变双目配置；有标定文件时
按 OpenCV `stereoRectify` JSON 做去畸变/校正。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `detector` | `red_quad` | 三选一：`red_quad` / `r1_block` / `usb_stereo` |
| `detection_rate_hz` | 5.0 | 定时检测频率；<=0 时按 5 Hz。只处理最新一对图像，处理慢时丢中间帧 |
| `sgbm_num_disparities` | 48 | 必须 16 的倍数；本场景最低 48，32 会截断近面 |
| `sgbm_block_size` | 7 | SGBM 匹配窗口，奇数 |
| `stamp_from_image` | false | 仿真必须 true，直接信任图像时间戳 |
| `red_ranges` | 空 | 红色 HSV 覆盖；空 = 默认值 |
| `blue_ranges` | S 下限 100 | 蓝色 HSV 覆盖；默认值 S 下限 70 会把仿真相机背景当蓝色，`merge_blue_groups` 单帧拖到约 2 s |
| `big_target_topic` | `target_face_big` | 大地块 TargetFace 话题 |
| `sky_target_topic` | `target_face_sky` | 天空块 TargetFace 话题 |
| `ground_target_topic` | `target_face_ground` | 绿色区域中心 TargetFace 话题 |
| `stack_target_topic` | `target_face_stack` | 堆塔目标 TargetFace 话题 |
| `big_child_frame_id` | `target_face_big` | 大地块 TF 子帧 |
| `sky_child_frame_id` | `target_face_sky` | 天空块 TF 子帧 |
| `ground_child_frame_id` | `target_face_ground` | 绿色区域中心 TF 子帧 |
| `stack_child_frame_id` | `target_face_stack` | 堆塔目标 TF 子帧 |
| `big_face_mode` | `layered` | 大地块选面：`layered`=最底层（含单层）顶面、其余层朝基座侧面；`frontal`=最正对相机可见面（仅旧 `all` 模式生效） |
| `detection_mode` | `all` | 发布模式：`all`/`ground`/`big_top`/`idle`/`handover`/`stack` |
| `ground_center_ttl_s` | 2.0 | 堆塔模式绿心缓存有效期（秒） |
| `stack_area_half_size` | 0.25 | 绿色塔区半边长（米）；块心在 ± 内才算塔成员 |
| `stack_max_big_layers` | 2 | 塔内允许的大地块层数；超过发 `stack-overflow` |
| `green_ranges` | 空 | 绿色 HSV 覆盖；空 = `usb_view.vision.ground` 默认值 |
| `ground_min_area_px` | 500 | 绿色区域最小轮廓面积（像素） |
| `calibration_file` | 空 | 双目标定 JSON；`view_sim` 默认指向仿真标定 |
| `detection_topic` | `/usb_stereo/detections` | JSON 诊断，含 `selected`、`ground`、类别、`frame_age_s`、`dropped_pairs`、`process_ms` |

## 通过判据

- 原版：`usb_view` pytest 64 项通过（2026-12-19 增加 4 项 sky 高度/排序测试）；
  `view/usb_stereo/test` 的
  `test_ground` / `test_latest_pair` / `test_target_mapping` 共 25 项通过
  （`test_scene` 依赖 MuJoCo 渲染环境，其 6dof 场景断言为历史遗留失败，
  HEAD 复跑同样失败）。绿色中心 `test_ground.py` 5 项通过（多连通域选择、掩码、
  反投影回环、合成正方形中心、小区域/深度尖峰拒绝）。
- ROS：大块面心 ≤20mm、法线 ≤3°、箱心 ≤15mm；天空块顶面心 ≤20mm、法线 ≤3°；
  绿色中心 TF 与真值水平误差 ≤20mm（离线实测 7.30mm，绿板顶面抬高 1 mm 后）。
- 堆塔：空塔发绿心（`POS_GROUND_CENTER`）、一层/两层发对应大块顶面
  （`POS_BOX_TOP`，任务侧 `layer_key=1/2`）、天空块在顶发 `stack-full`、
  超过两层发 `stack-overflow`；区外块不影响塔成员判断。塔顶天空块用实测高度
  （约 0.8 m）；三层后第四轮 `box_look` 读到 `stack-full`，循环
  `3 success, 0 failure` 退出，不再重复抓天空块。
- 离线矩阵视觉：召回 ≥90%、位置均值 ≤20mm、yaw 均值 ≤10°（大块与天空块
  均按 90° 旋转对称比较）。
- 离线 5D 抓取：顶面 + 四个侧面、每面 3×3 接触偏移；5D tool_axis 位置残差
  ≤5mm、工具轴误差 ≤5°；抓取点与其它块 AABB 不碰撞；机械臂连杆与其它块
  MuJoCo 几何距离 ≥5mm；沿被抓面法线抬升 5cm 后复验 IK 与碰撞。
  baseline 近侧全部物块必须通过，其余 case 只作如实报告。
- 低 CPU：检测进程 CPU 占用 ≤50%；同一时刻仅一个检测程序。

## 失败信号

| 现象 | 原因 |
| --- | --- |
| `no-pair` | 左右目图像时间差超过 `max_frame_skew_ms` |
| `no-intrinsics` / `intrinsics-size` | 两路 CameraInfo 缺失或分辨率与图像不符 |
| `tf-missing` | `base_link → 左/右光学帧` TF 链不通 |
| `no-target` | HSV/视差/聚类/尺寸约束未选出目标，见 `/usb_stereo/detections` 的 issues |
| `calibration-error` | 实机标定文件缺失或形状非法 |
| `no-ground` | 堆塔模式绿心不可见且缓存过期 |
| `stack-full` | 塔区最高成员是天空块，满塔（任务按正常完成处理） |
| `stack-overflow` | 塔区大地块超过 `stack_max_big_layers`，场景异常 |

## 与复制件的关系

算法细节、场景生成、批量评估与 golden baseline 见
`src/view/usb_view/README.md`。原版脚本需要含 mujoco 的解释器，运行方式：

```bash
cd src/view/usb_view
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/
python3 scripts/evaluate_vision.py
```
