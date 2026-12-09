# usb_view — MuJoCo 交接区双目视觉识别

在 MuJoCo 交接区场景中，用 17.5cm 高的双目相机识别大地块与天空块的位置/姿态。

## 项目结构

```
usb_view/
├── pyproject.toml          # uv 项目与依赖配置（uv.lock 需有网环境生成）
├── .gitignore
├── README.md
├── config/
│   ├── camera.json         # 仿真双目相机安装参数
│   └── camera_real.json    # 实机双目相机与检测参数
├── scenes/
│   ├── scene.xml           # 纯色无纹理场景
│   └── scene_textured.xml  # 纹理版场景（运行时自动生成，不入库）
├── assets/
│   └── textures/           # 程序化噪声纹理
├── outputs/                # 生成图与 JSON（可再生产物）
├── scripts/                # 可执行入口
│   ├── generate_scene.py
│   ├── camera_search.py
│   ├── vision_recognition.py
│   ├── evaluate_vision.py
│   ├── golden_baseline.py  # 黄金基线录制/比对
│   ├── benchmark_detection.py
│   ├── simulate.py
│   ├── vision_ui.py
│   ├── real_vision_ui.py   # 实机双目检测 UI / 预览 / headless
│   └── sim_vision_ui.py    # 仿真 + 双目检测联调 UI
├── usb_view/               # 共享库
│   ├── config.py           # 路径与相机配置
│   ├── constants.py        # 共享物理常量
│   ├── geometry.py         # 四元数/投影/look-at 公共几何
│   ├── scene/              # 场景生成子包
│   │   ├── layout.py       # 采样与堆叠布局
│   │   ├── xml.py          # XML 构建与纹理生成
│   │   └── preview.py      # 预览渲染与入口
│   ├── vision/             # 双目识别子包
│   │   ├── common.py       # 算法常量与统计工具
│   │   ├── stereo.py       # 双目相机与视差点云
│   │   ├── clustering.py   # 点云聚类与分层
│   │   ├── pose.py         # 竖直面拟合与位姿
│   │   ├── detection.py    # 检测结果类型与去重
│   │   ├── candidates.py   # 候选补测与过滤
│   │   ├── pipeline.py     # 识别主流程
│   │   └── io.py           # 结果导出与场景加载
│   ├── evaluation.py       # 批量评估
│   ├── camera_search.py    # 相机安装点搜索
│   ├── simulation.py       # 仿真 UI
│   ├── real_camera.py      # 实机采集、标定加载与世界系配置
│   ├── real_ui.py          # 实机 UI / 预览 / headless 主循环
│   ├── detection_ui/       # 检测 UI 子包
│   │   ├── runtime.py      # 多进程检测调度
│   │   ├── render.py       # 投影与立方体绘制
│   │   └── cli.py          # 参数解析与主循环
│   └── sim_vision_ui.py    # 共享 model/data 的联调主循环
└── tests/
    ├── test_scene.py
    ├── test_vision.py
    ├── test_detection_ui.py
    ├── test_geometry.py
    ├── test_real_camera.py
    └── golden/detections.json  # 黄金基线数据
```

## 依赖管理（uv）

项目用 `pyproject.toml` 声明依赖。当前机器无法访问 PyPI，已创建复用系统 Python 的 `.venv`（`--system-site-packages`），运行 uv 命令时需加 `--no-sync`：

```bash
uv run --no-sync python scripts/vision_ui.py
```

有网络环境可执行 `uv lock && uv sync` 生成锁文件并安装独立依赖。

## 使用

```bash
# 一键启动：MuJoCo 仿真 + 场景内双目相机实时检测（默认运行，参数透传）
./start.sh

# 生成纯色场景与预览图
python3 scripts/generate_scene.py

# 生成纹理场景（双目识别使用）
python3 scripts/generate_scene.py --textured

# 仿真 UI（纯色/纹理）
python3 scripts/simulate.py
python3 scripts/simulate.py --textured

# 双窗口实时双目检测 UI（主循环 30 FPS，自适应 3 个检测子进程；N 换布局并打印 seed）
python3 scripts/vision_ui.py

# 仿真 + 双目检测联调：同开 MuJoCo viewer 与左右目窗口，默认暂停
# 自适应 3/4 个检测子进程轮流处理帧，图像经共享内存传递，显示结果约滞后 3 帧
python3 scripts/sim_vision_ui.py --seed 1 --big-count 4 --sky-count 2
# viewer 中 Ctrl/Shift + 拖动调整物块；空格/P 继续或暂停，R 重置，Q/ESC 退出
# +/- 增减 big，[/] 增减 sky；数量变化会按同一 seed 重建场景

# 生成任意数量、带错位堆叠的纹理场景
python3 scripts/generate_scene.py --textured --big-count 6 --sky-count 3 --max-big-layers 3
python3 scripts/generate_scene.py --textured --stack-offset 0.1 --stack-yaw-deg 15

# 单场景双目识别
python3 scripts/vision_recognition.py

# 批量评估：旧 4 个错位场景 × 20 seed + 数量 3 档 × 10 seed
python3 scripts/evaluate_vision.py
# 只跑指定场景或 seed
python3 scripts/evaluate_vision.py --case mid --case many --seed 1

# 检测帧率基准：服务吞吐（连续提交）+ UI 30 FPS 提交模拟
python3 scripts/benchmark_detection.py --frames 90 --seeds 0,1,2 --out outputs/benchmark_detection.json

# 测试（ROS2 全局 pytest 插件会冲突，需禁用插件自动加载）
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/

# 黄金基线：录制/比对固定场景矩阵的识别输出（重构与算法回归验收）
python3 scripts/golden_baseline.py record
python3 scripts/golden_baseline.py compare --tolerance 1e-6
```

`scenes/scene_textured.xml` 是运行时生成产物（已加入 `.gitignore`）：不存在时由场景子包的 `ensure_textured_scene` 按默认 seed 42 自动重建，也可以手动执行 `python3 scripts/generate_scene.py --textured` 重新生成。

当前系统 Python（pixi science 环境）已安装全部依赖；`uv run --no-sync python scripts/xxx.py` 同样可用。

未安装项目包时，也可直接用现有解释器运行 `python3 scripts/xxx.py`（入口会自动把项目根加入 `sys.path`）。

### headless 模式

`--headless` 不创建任何 OpenCV/MuJoCo 窗口，stdout 每完成一帧输出一行 JSONL：

```bash
# 默认：静态场景只渲染一次并复用图像，4 个检测子进程，目标 40 FPS
python3 scripts/vision_ui.py --headless --frames 400 > detections.jsonl

# 一键启动脚本的 headless 入口（stdout 保持纯 JSONL，stderr 写入 outputs/start.log）
./start.sh --headless --frames 400 > detections.jsonl

# 需要逐帧重新渲染时（约 25 fps）
python3 scripts/vision_ui.py --headless --live-render --fps 0 --frames 100

# 无 DISPLAY 环境自动回退 MUJOCO_GL=egl
DISPLAY= python3 scripts/vision_ui.py --headless --frames 100
```

参数：`--fps`（headless 默认 40，0 不限速）、`--workers`（headless 默认 4）、`--frames`（完成 N 个检测帧后退出，默认 0 无限）、`--live-render`（关闭静态渲染缓存）。

JSONL 每行字段示例：

```json
{"frame_id":1,"detect_ms":67.99,"detections":[{"category":"big","position":[0.02,0.27,0.53],"quaternion":[0.999,0,0,0.042],"size":[0.35,0.35,0.35]}]}
```

- `frame_id`：提交帧号；结果按异步完成顺序输出，需要时序时下游按 `frame_id` 重排。
- `detect_ms`：该帧检测耗时（毫秒）。
- `detections`：无检测时为空数组。

stderr 在退出时输出汇总：`[headless] frames=400 avg_detect_fps=40.14 mean_detect_ms=... median_detect_ms=...`。验收口径：默认环境连续 `--frames 400` 的平均检测更新率 ≥40 Hz。

## 实机双目接入

实机链路与仿真完全隔离：`config/camera_real.json` 描述两颗 USB 相机、采集规格与检测参数；`config/stereo_calibration.json` 由外部双目标定工具导出，本项目只读取并做去畸变/立体校正，不包含标定实现。

### 硬件与设备名

- 目标硬件：两颗 ARC USB 相机（`05a3:9230`），采集规格固定为 `640x480@30 YUYV`。
- 两颗相机序列号相同，`/dev/v4l/by-id` 只能指向其中一颗，必须使用 `by-path` 固定：
  - 左目默认：`/dev/v4l/by-path/pci-0000:00:14.0-usb-0:3.2:1.0-video-index0`（`video4`）
  - 右目默认：`/dev/v4l/by-path/pci-0000:00:14.0-usb-0:3.1:1.0-video-index0`（`video6`）
- 实际左右以现场安装为准；若预览画面左右颠倒，交换 `camera_real.json` 里的两个设备路径，或在启动时用 `--left-device/--right-device` 覆盖。
- 两路各有一个采集线程持续取帧，主循环按时间戳取最近的一对；左右帧时间差超过 `max_frame_skew_ms`（默认 100ms）时跳过该对帧。
- 两颗相机如果接在同一个 USB2 HUB 上，可能出现只有先打开的一路能出图、第二路打开但读不到帧；请分接到不同 USB 控制器/端口。

### 启动方式

```bash
# 标定前先看左右原始画面（不做检测，不需要标定文件）
./start.sh --real --preview

# 完整实机检测：四窗口 2x2（左右相机 + 左右白底立方体视图）
./start.sh --real

# 实机 headless：stdout 输出 JSONL，跑 100 个检测帧后退出
./start.sh --real --headless --frames 100 > real_detections.jsonl

# 也可直接调用入口
python3 scripts/real_vision_ui.py --config config/camera_real.json
```

参数：`--preview`（仅预览）、`--headless`、`--frames`、`--fps`（默认 30）、`--workers`（UI 默认 3，headless 默认 4）、`--calibration`（覆盖标定路径）、`--left-device/--right-device`。未提供有效标定或 `T_world_cam` 时检测模式直接报错退出；运行中某路断流会自动重连并显示 `OFFLINE`，连续失败 5 次退出。

### camera_real.json

关键字段：

- `left_device` / `right_device`：左右目 `by-path` 设备路径。
- `width` / `height` / `fps` / `fourcc`：采集规格，必须与标定分辨率一致。
- `calibration_path`：标定 JSON 路径，相对路径按项目根目录解析。
- `T_world_cam`：4×4 行主序矩阵，把**校正后左目光学系**（x 右、y 下、z 前）变换到**交接区世界系**（z 向上，原点为 1m×1m 交接区中心）。检测输出位置均在该世界系下。
- `uvc`：可选的 UVC 控制字段（`auto_exposure`、`exposure`、`auto_white_balance`、`gain`、`brightness`、`contrast`、`saturation`），值为 `null` 表示保持相机默认；现场需要固定曝光/白平衡时再填写。
- `max_frame_skew_ms`：左右帧配对允许的时间差上限。
- `reconnect_attempts` / `reconnect_interval_s`：运行中断流重连次数与间隔。
- `color.red_ranges` / `color.blue_ranges`：HSV 阈值覆盖，格式为 `[[low, high], ...]`；缺省沿用仿真空口调出的默认值。
- `sgbm.num_disparities` / `sgbm.block_size`：SGBM 视差范围与块大小；缺省 80 / 5。

### 标定 JSON 接口

标定文件采用 OpenCV `stereoCalibrate + stereoRectify` 的直接产物，嵌套结构如下（数值仅为字段示意）：

```json
{
  "image_size": [640, 480],
  "left": {
    "K": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
    "D": [k1, k2, p1, p2, k3]
  },
  "right": {
    "K": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
    "D": [k1, k2, p1, p2, k3]
  },
  "stereo": {
    "R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    "T": [-0.06, 0, 0],
    "R1": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    "R2": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    "P1": [[fx, 0, cx, 0], [0, fy, cy, 0], [0, 0, 1, 0]],
    "P2": [[fx, 0, cx, Tx], [0, fy, cy, 0], [0, 0, 1, 0]]
  }
}
```

- `image_size` 必须与 `camera_real.json` 的 `width/height` 完全一致。
- 运行时用 `initUndistortRectifyMap` 生成左右目映射并 `remap`；基线由 `P2[0,3] / P2[0,0]` 得出，焦距/光心取 `P1`。
- 标定文件缺失或形状非法时，检测模式报错退出；`--preview` 不受影响。

### 验收口径

- `./start.sh --real --preview`：左右两路均正常出图，显示帧率 ≥25FPS。
- 实机检测：真实桌面场景稳定输出大块/天空块；世界系位置误差 ≤3cm、yaw 误差 ≤10°（卷尺/角尺抽测）。
- `./start.sh --real --headless --frames 100`：检测更新率 ≥10Hz。
- 回归：现有 pytest 全绿，仿真 `./start.sh --headless` 链路行为不变。

### 实机排查

- 某路全黑：先检查镜头盖、遮挡、镜头对焦与曝光；UVC `exposure/auto_exposure` 可临时手动覆盖。
- 第二路打开但读不到帧：优先怀疑 USB2 HUB 的等时传输限制，把两颗相机分接到不同 USB 控制器。
- 检测位置偏差大：确认标定分辨率与采集一致、`T_world_cam` 的相机轴向约定正确，并检查现场光照下 HSV 阈值是否覆盖实际颜色。

## 场景规格

- 交接区：1m × 1m 黄色区域，顶面 z=0；外围灰色地面。
- 大地块：35cm × 35cm × 35cm 红色立方体，数量由 `--big-count` 指定；默认 4 个仍保持原两个双层柱布局。
- 天空块：20cm × 20cm × 20cm，由红色、蓝色各 20cm × 20cm × 10cm 半块拼接（单刚体双 geom），数量由 `--sky-count` 指定，每块颜色朝向独立随机。
- 非默认数量走防重叠随机布局，大块层数由 `--max-big-layers` 与剩余空间共同决定；布局由随机种子确定。
- `scene.xml` 保持纯色无纹理；`scene_textured.xml` 增加轻微噪声纹理供双目匹配，并在缺失时自动生成。

## 双目相机（仿真）

- 光心高度 17.5cm，基线 6cm。
- 水平 120° / 竖直 90° 视场（无畸变），分辨率 800 × 462。
- 安装点由 `scripts/camera_search.py` 在 20 个布局上离线搜索；当前配置为交接区 +x 侧边外 `(0.7, 0, 0.175)`，朝向 `(0, 0, 0.2)`。

## 识别算法

1. **双目视差**：在颜色掩码包围盒 ROI 内做 SGBM（视差范围 80，左侧保留 96px 搜索边），`Z = f·B/d` 转深度。
2. **颜色分割与点云**：HSV 阈值分离红/蓝物块；彩色像素按 2×2 采样生成 3D 点云，滤除 `z<2m` 与 `|x|,|y|<1.5m` 之外的离群点，用 8mm 体素打包整数键去重；蓝色簇先合并邻近碎片、再按单块跨度拆分，纯红点留在红池。
3. **先分层后聚类**：纯红点按已知高 0.35m 生成 `z=0/0.35/0.70/1.05...` 动态层，只保留非空层，并丢弃层边界 ±1cm 接触面；每层内在 12mm 网格上做 26 邻接连通域聚类。层内碎簇先按 16cm 邻接合并，只有跨度接近完整大块（z≥24cm 或 XY≥30cm）的簇进入构建阶段。
4. **粘连拆分**：同层粘连簇按 XY 主跨度的密度谷递归切开，支持三个及以上相邻大块。
5. **结构先验补测**：以高置信大块为锚点，按同柱层高 0.35m、软约束 XY 半径 25cm 向上下逐层传播；窄条簇提供边缘回退位姿，单柱相邻层可补全缺失层，部分遮挡块因此可恢复。
6. **天空块与纯红补测**：含蓝色组按单块跨度拆分后检测；剩余纯红点按地面小簇找回只露红面的天空块；对无有效视差的小蓝色连通域，按 10cm 半块高度做单目测距兜底。
7. **位姿拟合**：每簇子采样不超过 900 点，用 16 次 2D 直线 RANSAC 拟合竖直侧面；天空块允许相邻面细化但单次修正不超过 19cm；yaw 由平面法向给出。
8. **验证与去重**：按可见像素量、可见覆盖率、投影轮廓内占比和立方体体积内点云率做校验；过滤大块与天空块体积重叠的冲突检测；按类别自适应去重，big 0.25m、sky 0.10m，不同类别之间不互相抑制。
9. **位姿可视化**：检测窗口在每个块心绘制位姿坐标系（X 红 / Y 绿 / Z 蓝，轴长取块半边长）。
10. **实时性**：UI 模式主线程保持 30 FPS 渲染与显示，检测进程按场景块数自适应：≤2 块 2 个、3–6 块 3 个、≥7 块 4 个；headless 模式默认静态场景只渲染一次并复用图像，4 个检测子进程按 40 FPS 提交并输出 JSONL。

## 实时性能

默认 4 大块 + 2 天空块、800×462 双目下实测（Intel Core Ultra 5 125H，18 线程，软件 GL，powersave governor）：

- UI 模式主循环保持 30 FPS 渲染与显示；检测进程按块数自适应：≤2 块 2 个、3–6 块 3 个、≥7 块 4 个。
- `scripts/benchmark_detection.py` 稳定段服务吞吐（连续提交，seed 0/1/2 均值）：对齐 36.3Hz、10cm 平移 36.9Hz、15° yaw 37.1Hz、平移+yaw 37.7Hz、少 52.2Hz、中 33.2Hz、多 29.5Hz。
- UI 30 FPS 提交模拟（seed 0）：对齐 30.1Hz、平移 29.9Hz、yaw 30.1Hz、both 30.0Hz、少 30.3Hz、中 30.0Hz、多 29.4Hz。
- 单帧检测中位：默认 4+2 约 65–75ms、少 50–80ms、中 105–120ms、多 125–150ms；SGBM 约 20–30ms，结构先验补测与验证约 25–40ms，其余为点云与统计。
- 说明：当前 CPU governor 为 powersave，持续满载会降频；多数量场景（10 big + 5 sky）在 4 进程下的重 seed 服务吞吐约 28–30Hz，是已确认的例外，需要稳定 ≥30Hz 时建议切换 performance governor 并复跑 `scripts/benchmark_detection.py`。

## 验收结果

`scripts/evaluate_vision.py` 默认跑旧四场景（对齐 / 10cm 平移 / 15° yaw 差 / 两者，各 20 seed）和新增数量三档（少 2+1 / 中 6+3 / 多 10+5，各 10 seed）。匹配改为类别约束 Hungarian，并统计 F1。

旧四场景全量结果（最终实测）：

| 场景 | 召回 | F1 均值 | 位置均值 / 最大 | 朝向均值 / 最大 | 分类 |
| --- | --- | --- | --- | --- | --- |
| 对齐 | 100% | 0.985 | 0.41cm / 1.28cm | 1.51° / 5.47° | 100% |
| 仅 10cm 平移 | 100% | 0.969 | 0.45cm / 2.05cm | 1.59° / 8.29° | 100% |
| 仅 15° yaw 差 | 100% | 0.977 | 0.53cm / 4.07cm | 1.59° / 7.83° | 100% |
| 平移 + yaw 差 | 100% | 0.974 | 0.45cm / 1.80cm | 1.62° / 8.80° | 100% |

数量三档全量结果（最终实测）：

| 场景 | 召回 | F1 均值 | 位置均值 / 最大 | 朝向均值 / 最大 | 分类 |
| --- | --- | --- | --- | --- | --- |
| 少（2 big + 1 sky） | 100% | 0.986 | 0.68cm / 1.53cm | 1.87° / 6.10° | 100% |
| 中（6 big + 3 sky） | 98.0% | 0.902 | 1.78cm / 11.94cm | 5.00° / 44.12° | 100% |
| 多（10 big + 5 sky） | 92.7% | 0.944 | 1.70cm / 9.55cm | 4.37° / 27.82° | 100% |

验收按 case 汇总口径：召回（总体）≥90%、位置均值 ≤2cm、朝向均值 ≤10°、F1 均值 ≥90%。最终结果中三档全部达标；默认四场景召回保持 100%，F1 较优化前提升、位置均值 ≤0.6cm、朝向均值 ≤2.5°，无回归。个别帧仍有位置/朝向极值，但不影响 case 汇总验收。

"可见"定义为物块在左目分割掩码中的像素 ≥ 其投影面积的 5%；完全被遮挡的物块不参与召回统计。联调 UI 允许任意 3D 拖动物块，但画面顶部会在大块倾角超过 5° 时提示“不保证位姿精度”。