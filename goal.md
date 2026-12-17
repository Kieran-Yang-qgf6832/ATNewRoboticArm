/goal 将六轴后抓前放场景完善为完整堆塔场景，并把 pick_back_place_front 任务扩展为两级堆塔流程：先抓 pick_big 放到 place_big 顶面，再抓天空块放到 pick_big 顶面；同时为天空块放置补齐「塔顶面」视觉，使天空块复用大地块的 box_look + box_move 放置流程。

First action: 阅读 src/view/scripts/generate_pick_back_place_front_scene.py、src/view/scripts/check_pick_back_place_front_scene.py、src/view/view/usb_stereo/target.py、src/view/view/usb_stereo/detector.py、src/tasks/tasks/6dof/pick_back_place_front.yaml、src/tasks/adapters/controller/target_face_provider.cpp、src/tasks/src/task_runner.cpp、src/launch_pack/config/ros2_controller_vision_pick_back_place_front_6dof.yaml，报告当前场景可搬块数量（应为 2）、usb_stereo 目标路数（应为 big/sky 两路）、task_runner 订阅的目标话题数与任务 step 数，然后开始实施。

Scope:
  - 场景生成链：src/view/scripts/generate_pick_back_place_front_scene.py；生成产物 src/arm_model/model/scene_vision_stereo_pick_back_place_front.xml、src/arm_model/model/stereo_truth/scene_vision_stereo_pick_back_place_front.json；
  - 场景验收：src/view/scripts/check_pick_back_place_front_scene.py；
  - 视觉链路：src/view/view/usb_stereo/target.py、src/view/view/usb_stereo/detector.py、src/view/config/usb_stereo/detector.yaml、src/view/view/usb_stereo/test/test_target_mapping.py、src/view/launch/view_sim.launch.py（如参数需要）；
  - 话题契约：src/robot_msgs/include/robot_msgs/contracts.hpp、src/robot_msgs/contracts.yaml；
  - 任务订阅链：src/tasks/adapters/controller/target_face_provider.hpp、src/tasks/adapters/controller/target_face_provider.cpp、src/tasks/context/task_context.hpp、src/tasks/src/task_runner.cpp 及其相关测试；
  - 控制器 overlay：src/launch_pack/config/ros2_controller_vision_pick_back_place_front_6dof.yaml（补天空块 suction/hold weld 与 grasp_block_state）；
  - 任务：src/tasks/tasks/6dof/pick_back_place_front.yaml；如现有 step 无法完成天空块放置，可在 src/tasks/steps/ 与 src/tasks/task_manager/ 做最小扩展；
  - 复用现有负载配置 src/tasks/config/6dof/payloads.yaml 中的 sky（不得重复定义）；
  - 文档：docs/execute/六轴后抓前放场景.md、docs/execute/03-视觉链路/usb_stereo.md、docs/execute/05-任务层与序列/sequences/pick_back_place_front.md，新建 docs/adr/2026-12-17/ 与 docs/changelog/2026-12-17/ 条目并更新索引。

Constraints:
  - 场景必须由 generate_pick_back_place_front_scene.py 生成，禁止手改 MJCF；如需改模板，必须同步修改 src/view/scripts/generate_stereo_scenes.py 中的共享模板并保持其他场景生成结果不变；
  - 天空块沿用现有 sky 语义：0.2 m × 0.2 m × 0.1 m、0.2 kg、上下双色材质、category=sky；
  - 天空块初始位于机械臂后方（-x）地面，位置由实现自动选点：必须满足机械臂顶面抓取 IK 可达、与 pick_big 和机械臂无几何干涉、初始静止稳定，且不在 cam_left/cam_right 视野内；最终坐标写入 truth JSON；
  - 天空块为可搬块：freejoint、suction_weld_sky、hold_weld_sky、place_anchor_sky；overlay 的 equality_names/hold_equality_names 与 grasp_block_state.body_names 同步加入天空块；
  - 视觉新增：在 usb_stereo 同一次识别的 selected['big'] 上新增第三路目标，话题、TF 与 child_frame_id 统一为 `target_face_big_top`；该路对选中的大地块始终发布顶面面心与顶面姿态（position_source=POS_BOX_TOP，法线 +Z、pose 的 +Z 指向箱内），与大地块层数无关；
  - 现有 `target_face_big` 的 layered 语义必须保持不变（最底层/单层发顶面，其余层发最朝向基座的侧面）；不得为此改变 usb_stereo 的识别与选块排序规则，也不得启动第二个检测进程或重复识别；
  - `target_face_big_top` 同步接入 robot_msgs 契约、detector.yaml 默认参数与 task_runner/TargetFaceProvider 订阅；新增 ROS 参数必须 declare/auto_declare，话题名、TF 名与 child_frame_id 三者一致；
  - 保持 pick_big、place_big 的初始位姿、相机 cam_left/cam_right、0.5 m×0.5 m 绿色地面及既有视觉/IK 验收基线不变；
  - 任务保持名称 pick_back_place_front，src/launch_pack/launch/pick_back_place_front_sim.launch.py 的默认调用方式不变；流程为：reset → box_look 缓存 place_big 顶面（target_face_big）→ 抓 pick_big 放 place_big 顶面 → box_look 缓存塔顶面（target_face_big_top）→ 抓天空块放 pick_big 顶面 → reset → idel；
  - 天空块抓取使用关节空间（后方不在相机视野内），抓天空块步骤使用现有 sky payload（质量 0.2 kg），不得写死负载参数；
  - 天空块放置流程必须与现在放置大地块一致：box_look 缓存 `target_face_big_top` → box_move 使用 `use_cached_snapshot: true` + `tool_offset` + 按天空块 0.2 m × 0.2 m × 0.1 m 计算的 offset → 下降 → tool release → 退开；禁止用 /grasp_block_state 或场景真值绕过视觉定位；
  - 统一用 ./build.sh 构建，禁止直接 colcon build，禁止混用两种构建方式；
  - 实时路径：ArmController::update() 与 FSM enter/run/check_switch/exit 禁止 ROS 参数读写和动态内存分配；不得破坏保持命令锁存（F1/C4）；
  - 新增控制器参数必须 auto_declare，并同步 YAML、URDF <ros2_control> 接口标签与插件 XML（C6）；
  - 不得重命名 idel、Paramter 等既有契约/拼写；
  - 禁止通过修改测试、调小阈值或删除检查项来通过验收；
  - 文档按 CLAUDE.md 任务收尾要求同步，并运行 python3 docs/tools/check_docs.py。

Done when:
  1. `python3 src/view/scripts/generate_pick_back_place_front_scene.py` 退出码 0；生成的 MJCF 含 pick_big、place_big、sky 三个可搬块（sky 带 freejoint 与 suction_weld_sky/hold_weld_sky），truth JSON 的 blocks 与 movable_blocks 均为 3 项且包含 sky 初始位姿；
  2. `python3 src/view/scripts/check_pick_back_place_front_scene.py` 退出码 0 且最后输出 `结果: PASS`；新增检查覆盖：三块初始位姿误差 ≤10 mm、sky 与机械臂及 pick_big 的最小几何距离 ≥5 mm、sky 顶面 IK（放宽模型）可达，且原有 place_big 检测、投影边距、绿色地面、base_link 位置检查全部保持通过；
  3. `python3 -m pytest src/view/view/usb_stereo/test/test_target_mapping.py -q` 与 `./build.sh --packages-select robot_msgs arm_controller arm_model launch_pack view tasks` 均退出码 0；测试新增用例覆盖：中层大地块在 `target_face_big` 下发侧面、在 `target_face_big_top` 下发顶面 POS_BOX_TOP，天空块仍发顶面；
  4. ROS 视觉验收：`ros2 run view check_sim_vision` 对 `target_topic:=/target_face_big_top`、`target_kind:=top_face` 退出码 0——初始场景（place_big 单层）顶面心误差 ≤20 mm 且 position_source=POS_BOX_TOP；任务堆塔后（pick_big 为中层）顶面心误差 ≤20 mm 且 position_source=POS_BOX_TOP；同一时刻 `/target_face_big` 仍按 layered 规则对应 pick_big 中层发侧面（POS_DEPTH_CLOUD）；
  5. `ros2 launch launch_pack pick_back_place_front_sim.launch.py headless:=true` 实跑，日志出现 `box_look: cached frame 'target_face_big_top'`、`box_move: frame 'target_face_big_top'`（位置误差 ≤0.01 m）与 `task 'pick_back_place_front' finished`，且无任务失败/恢复日志；
  6. 任务结束后 `/grasp_block_state/free_joint_states`：place_big 为底层 z≈0.175 m、pick_big 为中层 z≈0.525 m、sky 为顶层 z≈0.75 m，三者水平中心相对 place_big 偏差 ≤20 mm，相邻块高度差分别为 0.35 m 与 0.225 m（±20 mm），无穿插；
  7. 任务日志出现 `weld ATTACHED 'suction_weld_sky'` 对应天空块抓取成功，且结束时所有 suction weld 均 released；
  8. 更新 docs/execute/六轴后抓前放场景.md（3 块布局、sky 初始位姿、`target_face_big_top` 语义、任务新流程与实测日志）、docs/execute/03-视觉链路/usb_stereo.md（第三路目标说明）、docs/execute/05-任务层与序列/sequences/pick_back_place_front.md，新建 docs/adr/2026-12-17/ 与 docs/changelog/2026-12-17/ 条目并更新索引；`python3 docs/tools/check_docs.py` 退出码 0。

Stop if:
  - 机械臂后方找不到同时满足顶面 IK 可达、与 pick_big/机械臂最小距离 ≥5 mm 且静止稳定的天空块初始点：停止并报告候选点与失败原因，不得改用不可达或干涉布局；
  - 新增 `target_face_big_top` 需要改动 `target_face_big` 的 layered 行为、识别算法或选块排序，或导致现有 usb_stereo 测试回归：停止并说明冲突；
  - 天空块放置无法通过 `target_face_big_top` 视觉完成、需要改用 /grasp_block_state 或场景真值替代：停止并报告视觉失败数据，不得绕过视觉；
  - 完成任务扩展需要修改 robotic_arm_sim_pregrasp.urdf 的关节限位、相机参数、绿色地面尺寸或 pick_big/place_big 已验收位姿：停止并说明原因，等待确认；
  - check_pick_back_place_front_scene.py 的既有验收项或现有单元测试出现回归：停止，禁止修改测试或放宽阈值；
  - ./build.sh 或 ROS 启动失败且与本次改动无关（环境/依赖问题）：停止并报告完整命令与错误输出，不得用 colcon build 绕过；
  - 任务实跑结果达不到 Done when 6 的塔形精度、需要放宽阈值：停止并贴出 /grasp_block_state/free_joint_states 实测数据；
  - 需要新增第三方依赖或修改 third_party/：停止确认。