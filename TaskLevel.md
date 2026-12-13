# 任务层架构规范

- 状态：v1.0（2026-12-13 实施）
- 关联：[ADR 2026-12-12/1715 任务层组件化重构](docs/adr/2026-12-12/1715-任务层组件化重构.md)、[ADR 2026-12-13/1000 任务层分层重构落地](docs/adr/2026-12-13/1000-任务层分层重构落地.md)、[设计约束 C1–C10](docs/adr/2026-11-13/1928-设计约束C1-C10.md)、[任务层与序列文档](docs/execute/05-任务层与序列/README.md)
- 规范用语：**必须（MUST）**、**应当（SHOULD）**、**可以（MAY）**

## 1. 目的与范围

本规范定义任务层的职责划分、依赖方向、接口契约、配置规则与迁移约束，适用于
`src/tasks` 的重构与后续演进。

本规范不改变 `arm_controller` 实时路径的约束：任务层运行在普通 ROS 节点线程，
允许阻塞式服务调用与内存分配，但不得被控制器实时路径调用，也不得假设任何实时性。

## 2. 术语与职责

| 概念 | 一句话定义 | 不负责 |
| --- | --- | --- |
| Task | 单文件 YAML 定义的作业单元，由有序的 Step 实例组成 | 运动执行、状态机控制、通信 |
| Step | Task 中的一步；按类型对应一个 handler 与一份默认配置 | 失败回退、跨步骤调度 |
| Module | 无外部 I/O、可独立单测的领域能力 | 话题/服务/TF/GUI 等通信 |
| Adapter | 协议与传输适配层，把外部系统转换为任务层窄接口 | 业务语义与运动决策 |
| TaskContext | Task 级共享状态与依赖注入容器 | 通信实现 |
| Task Manager | Task 的注册、加载、校验、调度与统一失败收尾 | 具体运动逻辑 |
| UI | Step 的交互输入与显示实现 | 直接操作控制器 |

### 2.1 Task

- 定义：一个可执行的作业单元，用单个 YAML 文件描述，内容是有序的 Step 实例列表。
- 职责：声明步骤组合、引用命名目标点、覆盖 Step 默认配置。
- 约束：Task 文件不包含脚本、表达式或任意代码；条件、循环、重试等行为必须由
  组合型 Step（如 `retry`、`if`）实现，不得在 YAML 中引入编程能力。
- 组织：`src/tasks/tasks/<task_name>.yaml`，一个文件一个 Task。

### 2.2 Step

- 定义：Task 中的一步，是**Step 类型**的一个实例。同一类型可在一个 Task 中多次出现，
  每次实例可有不同参数。
- 职责：实现 `validate()` 与 `run()`，返回 `StepResult`；不直接切换控制器状态。
- 组织：每个 Step 类型一个子目录，包含 handler 源码与该类型的默认配置文件。
- 接口契约见第 4 章。

### 2.3 Module

- 定义：无外部 I/O、可独立单测的领域能力，例如残差验收、姿态换算、运动规划策略。
- 判定准则（全部满足才是 Module）：
  1. 不包含 ROS、网络、文件、GUI、时钟之外的外部系统调用；
  2. 不依赖 Step 或 Task；
  3. 可以通过纯函数或窄接口注入进行单元测试；
  4. 为至少一个 Step 提供能力（复用数量是结果，不是定义依据）。
- 典型 Module：`MotionVerifier`（关节/位置/姿态/工具轴误差）、`motion_math`（四元数与
  工具轴换算）、`CartesianReference`（world/base 验收口径换算）、`PregraspPlanner`（搜索策略）。
- 反例：tf2 订阅与 Buffer、话题发布器、Qt 窗口——这些属于 Adapter 或 UI。

> 判定方法：如果一个能力换成另一种传输方式（ROS 1、串口、mock）后逻辑不变，它应
> 藏在 Adapter 后面；如果换传输方式后这段逻辑仍然需要，它就是 Module。

### 2.4 Adapter

- 定义：把外部系统（arm_controller、视觉节点、上位机等）适配为任务层窄接口的实现层。
- 目录分两类：
  - `adapters/controller/`：与 arm_controller 通信（参数服务、轨迹话题、关节状态、TF、视觉目标消息）；
  - `adapters/external/`：与控制器之外的系统通信，确有 Task 专属协议时按 Task 建子文件。
- 判定准则：有 I/O 副作用、依赖 ROS/网络/文件/GUI 的实现必须是 Adapter。
- **TF 归属**：`tf2_ros::Buffer` 监听与查询实现属于 Adapter；`IFrameProvider` 是
  Adapter 实现的窄接口，接口定义不属于任何实现层；world/base 口径换算、补偿判断等
  领域逻辑属于 Module。
- 接口契约：同步调用必须带超时；失败通过返回值表达，不抛异常；不得在 ROS 回调中阻塞。

### 2.5 TaskContext

- 定义：Task 级共享状态与依赖注入容器的集合，只持有窄接口引用或值语义数据。
- 存放内容：
  - 任务参数与命名目标点解析结果；
  - 跨 Step 共享的快照（如 `BoxGoal`、起点位姿）；
  - 任务级黑板（失败原因、警告计数）；
  - 对 Adapter 窄接口的引用（构造注入）。
- **禁止**：直接持有 `rclcpp` 订阅/发布器/服务客户端/`tf2_ros::Buffer`，这些必须在 Adapter 中。
- 组织：按领域分文件（如 `task_context/task_params.hpp`、`targets.hpp`、`blackboard.hpp`），
  每个领域提供只读访问器；写入只允许在明确的入口（Task 开始、目标解析完成时）。
- 生命周期：Task 执行期间有效；每次 Task 开始必须重置任务级状态，避免跨 Task 残留。

### 2.6 Task Manager

- 定义：任务层的唯一编排者，负责 Task 的注册、加载、校验、执行与失败收尾。
- 职责：
  - 扫描/注册 Task 文件，维护任务名与路径索引；重名必须在加载期拒绝；
  - 加载并**全量校验** Task 配置（未知步骤类型、未知字段、缺失参数一律拒绝）；
  - 按作用域创建 Module 实例并注入 Step（见第 7 章）；
  - 顺序执行 Task 的 Step 列表，处理超时、取消与失败回退；
  - 发布任务状态（沿用现有 `task_status` 文本约定）。
- 不负责：具体运动逻辑、通信实现、UI 事件循环。

### 2.7 UI

- 定义：Step 的交互输入与显示实现，属于输入适配层的一种。
- 组织：**按 Step 组织**（如 `ui/joint_console/`），Task 只声明是否启用 UI；
  Task 级专属交互流程才允许建 Task 子目录。
- 约束：必须实现统一的输入接口（如 `IConsoleInput`）；不得直接调用 Adapter；
  无 GUI 环境必须降级为终端或明确报错；Qt 实现必须与 `tasks_core` 构建隔离。

## 3. 分层与依赖规则

### 3.1 依赖方向

```
            ┌──────────────┐
            │  Task (YAML) │
            └──────┬───────┘
                   │ 加载/校验
            ┌──────▼───────┐        ┌──────────────┐
            │ Task Manager │───────▶│  TaskContext │
            └──────┬───────┘  注入   └──────────────┘
                   │ 创建/调度
            ┌──────▼───────┐
            │     Step     │
            └───┬──────┬───┘
                │      │
      ┌─────────▼──┐ ┌─▼──────────────┐
      │   Module   │ │  Adapter 接口   │
      └────────────┘ └───────▲────────┘
                             │ 实现
                      ┌──────┴───────┐
                      │   Adapter    │
                      └──────────────┘
```

强制规则：

1. 依赖只能自上而下，禁止 Module 反向依赖 Step/Task，禁止 Adapter 包含业务决策。
2. Step 只能依赖窄接口（构造注入），不得 `new` 具体 Adapter 实现。
3. Module 不得 include ROS/Adapter 实现头文件；需要数据时通过接口或值对象获取。
4. `tasks_core` 不得链接 Qt；Qt 相关实现只能位于 `tasks_console_ui`（现有约束保持）。
5. 禁止循环依赖；接口定义集中在 `context/step_interfaces.hpp`（或后续 `interfaces/` 目录）。

### 3.2 职责矩阵

| 能力 | 归属 | 不放在 |
| --- | --- | --- |
| 读取控制器状态、切换 `exp_state` | Adapter | TaskContext、Step |
| `/joint_states` 订阅 | Adapter | Step |
| 轨迹话题发布 | Adapter | Module |
| TF 查询实现（tf2 Buffer） | Adapter | Module |
| world/base 口径换算、补偿判断 | Module | Adapter |
| 残差/姿态/工具轴误差计算 | Module | Step（避免各 Step 重复实现） |
| 目标点解析与跨 Step 快照 | TaskContext | Adapter |
| 步骤注册与分派 | Task Manager | Step |
| 失败回退 `idel` | Task Manager | Step |
| 关节控制台交互 | UI（Step 输入源） | TaskContext |

## 4. Step 规范

### 4.1 目录与文件

```
src/tasks/steps/<step_type>/
├── <step_type>_handler.hpp
├── <step_type>_handler.cpp
└── <step_type>.yaml        # 该类型的默认配置（容差、时长等）
```

- 类型名必须与目录名、YAML 文件名一致。
- 新增 Step 类型 = 新增一个子目录并在 Step 注册表注册，不允许修改其他 Step。

### 4.2 接口契约

```cpp
struct StepResult {
    bool ok{true};
    std::string message;   // 成功为空；失败为可直接展示的原因
};

class StepHandler {
public:
    virtual ~StepHandler() = default;

    virtual const StepDescriptor& descriptor() const = 0;     // 类型名、所需字段、可覆盖字段白名单
    virtual bool validate(Step* step, std::string* error) const = 0;  // 允许补全默认值，不得访问硬件
    virtual StepResult run(const Step& step) = 0;             // 不得抛异常
};
```

- `validate()` 必须幂等、无副作用（除补全默认值），不得访问硬件或网络。
- `run()` 必须把所有失败转换为 `StepResult`，不得抛出异常；不得直接切换 `idel`。
- `run()` 内部所有阻塞等待（状态等待、服务调用、UI 事件）必须受 `step_timeout` 约束，
  超时返回失败。
- 取消语义：收到取消请求后，`run()` 必须尽快停止下发新指令并返回失败；
  统一收尾由 Task Manager 执行。
- Step 不得持有跨 Task 的全局状态；需要跨 Step 数据时必须通过 TaskContext。

### 4.3 默认配置

- 每个 Step 类型的 `<step_type>.yaml` 必须包含该类型全部可覆盖字段的默认值；
- 未知字段必须拒绝（字段白名单）；
- 默认配置在安装时随包分发，运行时按类型查找，不依赖工作目录。

## 5. Task 规范

### 5.1 文件格式

- 唯一格式：**YAML**（不再保留 XML 选项）。
- 一个 Task 一个文件：`src/tasks/tasks/<task_name>.yaml`。
- 结构示例：

```yaml
name: pick_demo
description: 复位后抓取并抬升
steps:
  - {type: reset}
  - {type: joint_move, to: ready, duration: 3.0}
  - {type: tool, action: suck}
  - {type: wait, duration: 1.5}
  - {type: cart_move, offset: [0.0, 0.0, 0.05], duration: 2.0}
  - {type: idel}
```

- 命名目标点（`points` / `positions`）可以放在 Task 内，也可以引用共享库文件；
  引用关系必须在加载期解析并校验。

### 5.2 执行语义

- **执行模型**：第一版为线性序列，按声明顺序逐步执行；任何一步失败即 Task 失败。
- **失败处理**：停止后续步骤，向控制器请求切回 `idel`，发布失败状态，返回失败。
  Step 不自行回退。
- **超时**：每步受 `step_timeout` 约束（默认 30 s，可由 runner 参数覆盖）；
  超时等价于该步失败。
- **取消**：进程收到 SIGINT/急停相关事件后，当前步尽快退出，Task Manager 停止调度并回 `idel`。
  物理急停是唯一硬停机手段，任务层不得假设固件看门狗（R5）。
- **退出码**：沿用现状——成功 0，失败或前置条件不满足 1。
- **扩展点**：若需要条件、循环、重试，必须新增组合型 Step 实现；Task 文件格式不变。

### 5.3 配置覆盖规则

优先级从低到高（字段级合并）：

1. Step 类型默认配置 `<step_type>.yaml`；
2. Task 全局段（跨步骤共享配置）；
3. Task 序列中该步骤的字段。

- 只有 handler 在 `descriptor()` 中声明的**可覆盖字段白名单**允许被覆盖；
  白名单外字段出现在 Task 中必须加载失败。
- 覆盖采用字段级合并，不允许整段替换；类型与取值范围在加载期校验。
- 同一字段在三个层级重复定义时，按上述优先级取最高层。

### 5.4 安全字段约束

- 容差、最大漂移、轴角容差等安全相关字段必须由 handler 声明**硬上限**，超出上限的配置
  在加载期直接拒绝，不允许写入 Task 文件。
- 诊断性放宽（如临时放大 `tolerance`、`axis_tolerance_deg`）只允许通过 runner 运行时参数
  注入，并必须在启动日志与 `task_status` 中输出警告；不得作为 Task 的默认值提交。
- 任何安全字段的放宽都必须有对应的回退计划与验收记录。

## 6. Task Manager 规范

- **注册**：启动时扫描 `tasks/` 目录或读取索引文件，构建「任务名 → 文件路径」映射；
  重复任务名、缺失文件、解析失败必须在启动期报错，不允许带病运行。
- **校验**：加载 Task 时完成全部语义校验（步骤类型、字段白名单、目标点存在性、类型/范围），
  校验失败不执行任何步骤。
- **实例化**：按第 7 章的作用域创建 Module，并注入 Step；Step 实例按 Task 创建，
  执行结束后销毁。
- **调度**：同一进程同一时刻只执行一个 Task；执行期间不接受第二个 Task 并发请求，
  可以排队或拒绝，规则由 runner 决定并在文档中写明。
- **状态机**：`pending → running → finished | failed | cancelled`；状态变化必须发布到
  `task_status`，文本约定沿用现有格式。
- **失败收尾**：任何 Step 失败、超时、取消，统一由 Task Manager 请求 `idel` 并发布失败原因。

## 7. Module 规范

### 7.1 生命周期与作用域

| 作用域 | 适用对象 | 创建者 | 销毁时机 |
| --- | --- | --- | --- |
| 进程级 | 无状态纯函数/常量（`MotionVerifier`、`motion_math`） | 静态或栈上使用 | 进程结束 |
| Task 级 | 持有 Task 上下文或缓存的 Module（`PregraspPlanner`、`BoxTargetStore`） | Task Manager | Task 结束 |
| Step 级 | 仅单步使用、无复用价值的能力 | Step 自身 | Step 结束 |

- 创建者持有所有权（`unique_ptr`）；注入给 Step/其他 Module 时只传引用，不转移所有权。
- 跨 Task 复用只允许无状态 Module；有状态 Module 每次 Task 必须重新创建或显式 `reset()`。
- Module 不得持有 ROS 句柄；需要外部数据时依赖 Adapter 窄接口，由 Task Manager 注入。

### 7.2 实现要求

- 纯计算 Module 优先设计为自由函数或静态方法，避免无意义的状态。
- 需要配置的 Module 构造函数接收值对象配置，不在内部读取 YAML/ROS 参数。
- Module 的公开头文件不得包含 `rclcpp`、`tf2_ros` 等实现依赖（接口参数使用值类型）。

## 8. Adapter 规范

### 8.1 目录

```
src/tasks/adapters/
├── controller/
│   ├── controller_state_client.{hpp,cpp}
│   ├── joint_state_provider.{hpp,cpp}
│   ├── trajectory_sink.{hpp,cpp}
│   ├── frame_provider.{hpp,cpp}      # tf2 实现
│   ├── target_face_provider.{hpp,cpp}
│   └── tool_command_publisher.{hpp,cpp}
└── external/
    └── <task_name>/...               # 仅确有 Task 专属外部协议时创建
```

### 8.2 契约

- 所有同步调用必须提供超时参数（服务等待、请求超时），超时返回失败而不是无限阻塞。
- 失败通过返回值/错误码表达；不得抛异常穿过 Step 边界。
- 不得在 ROS 回调中执行长时间计算或阻塞等待。
- Adapter 不得包含运动决策（如何选点、如何验收）；这些属于 Module 或 Step。
- 话题名、服务名、frame 名通过配置注入，不得硬编码。

## 9. TaskContext 规范

- 只存放 Task 级状态与窄接口引用，不存放通信对象本身。
- 按领域分文件，例如：

```
src/tasks/context/
├── step_interfaces.hpp        # Step 依赖的窄接口集合
├── task_context.hpp/.cpp      # 容器与门面（只组合接口）
├── task_params.hpp            # 任务参数
├── task_targets.hpp           # 命名目标点、目标快照
└── task_blackboard.hpp        # 失败原因、警告计数
```

- 每个领域提供只读访问器；写入必须通过明确方法（`set_*`），禁止公开可变成员。
- 线程模型为单线程（见第 11 章），不需要锁；若未来引入并发，必须重新评审。
- 每次 Task 开始重置任务级状态；跨 Task 不共享可变数据。

## 10. UI 规范

- 按 Step 组织：`src/tasks/ui/<step_type>/`，实现该 Step 的交互输入与显示。
- Task 级 UI（任务整体流程面板）仅在 Step UI 无法表达时创建，目录为 `ui/tasks/<task_name>/`。
- UI 必须实现统一输入接口（`try_pop_line`/`pump_events`/状态更新），不得直接调用 Adapter。
- UI 事件循环由任务线程驱动（现状 `pump_events` 模式），不得阻塞超过单步预算。
- 无 DISPLAY 环境必须降级为终端输入或明确报错；Qt 依赖只能存在于 `tasks_console_ui` 库。

## 11. 非功能约束

### 11.1 线程模型

- 任务层运行在普通 ROS 节点线程，单线程自旋；允许阻塞式服务调用与内存分配。
- 同一进程同一时刻只执行一个 Task；不引入任务级并发。
- UI 在任务线程内泵事件，不单独起 Qt 线程。
- 服务调用必须带超时（如 `SolveIK` 的 `service_wait_s` / `request_timeout_s`），
  禁止无限等待。

### 11.2 实时与安全

- 任务层不承诺任何实时性，不得被 `ArmController::update()` 或 FSM 实时路径调用。
- 急停/断链时任务层只能停止下发并请求 `idel`；不得依赖软件看门狗。
- 所有运动步骤必须遵守 C1（零位形不做笛卡尔运动）、C4（保持命令锁存）等现有设计约束。

### 11.3 构建

- `tasks_core` 不链接 Qt；`tasks_console_ui` 承载 Qt 输入实现；`task_runner` 链接两者。
- 新增第三方依赖必须更新构建文档与 CI 脚本，遵循单一构建入口 `./build.sh`。

## 12. 可观测性

- 日志必须包含：Task 名、Step 类型、阶段（validate/run/finish/fail）、结果与关键数值。
- `task_status` 文本约定保持现状：
  - `sequence:pending <name>`
  - `sequence:finished <name>`
  - `sequence:failed: <原因>`
  - `sequence:warning: <原因>`
  - `idle; waiting for a new task_sequence parameter`
- 失败原因必须是可直接展示的中文/英文短句，包含关键数值（误差、阈值、超时值）。

## 13. 测试策略

| 层 | 测试方式 | 要求 |
| --- | --- | --- |
| Module | 纯单元测试（gtest），无 ROS | 每个公开函数覆盖正常/边界/非法输入 |
| Step | 注入 Fake Adapter/Module，覆盖 `validate` 与 `run` 成功/失败路径 | 不得依赖真实控制器 |
| Task 配置 | 表驱动解析/校验测试（未知类型、未知字段、缺字段、类型错误） | 全量加载期校验 |
| Adapter | 仿真环境集成测试（可选） | 超时与错误路径必须覆盖 |
| Task 端到端 | 仿真序列回归（reset/joint/cart/pos/box 等） | 退出码与关键日志与基线一致 |

- 门禁命令沿用 ADR 1715：`./build.sh --packages-select tasks` 后运行各测试目标。
- 新增 Step 必须同时提交 validate 测试；新增 Module 必须有单元测试。

## 14. 目标目录结构

```
src/tasks/
├── task_manager/                 # Task Manager：注册、加载、校验、调度
├── tasks/<arm_type>/             # 每个 Task 一个 YAML 文件（6dof/、4dof/）
├── steps/<step_type>/            # Step handler + 默认配置
├── steps/common/                 # 多 Step 复用的运动执行器
├── modules/                      # Module：verify、motion_math、planning...
├── adapters/
│   └── controller/
├── context/                      # 窄接口 + TaskContext 数据
├── ui/<step_type>/               # 按 Step 组织的交互实现（joint_console/）
├── config/<arm_type>/            # 每臂型全局默认（global.yaml）
├── config/tasks*.yaml            # 臂型入口（global_config + task_dir）
└── src/task_runner.cpp           # 薄入口
```

## 15. 迁移映射与兼容约束

### 15.1 现状 → 目标映射

> 本节记录 2026-12-12 迁移前的现状；v1.0 实施后实际结构见第 14 章。

| 现状 | 目标位置 | 备注 |
| --- | --- | --- |
| `executor/task_executor.*` | `task_manager/task_manager.*` | 只保留编排、校验、失败收尾 |
| `executor/step_registry.*` | `task_manager/step_registry.*` | 注册与分派 |
| `executor/steps/*` | `steps/*` | handler 与默认 YAML 原样迁移 |
| `executor/verify/motion_verifier.*` | `modules/verify/` | 需接入各运动组件 |
| `executor/motion_math.*`、`motion_common.*` | `modules/` | 纯计算部分；等待/状态模板视归属拆分 |
| `executor/io/ik_client.*`、`tool_command_publisher.*` | `adapters/controller/` | ROS 服务/话题适配 |
| `executor/io/stdin_console_input.*` | `ui/<step>/` 或 `adapters/` | 输入源实现 |
| `executor/io/qt_console_input.*`、`joint_console_ui.*` | `ui/joint_console/` | 保留 `tasks_console_ui` 库 |
| `context/task_context.*` | `context/` | 拆出通信实现到 `adapters/controller/` |
| `executor/config/task_config_loader.*` | `task_manager/task_config_loader.*` | 配置加载与校验 |

### 15.2 迁移顺序

1. **语义归位**：先按规范统一接口与职责（Module 接入、TaskContext 减负、Adapter 接口化），
   目录可暂不动；每步保持可编译、可回归。
2. **目录搬迁**：按目标结构迁移文件并调整构建目标，行为不变。
3. **清理**：删除旧入口、重复实现与兼容层，更新文档索引。

### 15.3 兼容约束

- YAML 步骤语义、话题/参数接口、退出码、关键日志字段保持不变；
- 现有单测与仿真回归序列作为等价性门禁（`reset_then_joint`、`ready_then_cart`、
  `pos_move_demo`、`waypoints_joint_1`、`waypoints_cart_2` 等）；
- 设计约束 C1–C10 不得被新结构破坏；
- 迁移期间不得同时混用普通 `colcon build` 与 `./build.sh`。

## 16. 符合性检查清单

- [ ] 新代码能明确回答「属于 Task / Step / Module / Adapter / TaskContext / UI 哪一层」。
- [ ] Module 不包含 ROS/网络/文件/GUI 依赖，可独立单测。
- [ ] Step 只依赖窄接口，构造注入，不 `new` 具体 Adapter。
- [ ] Task YAML 无未知字段，覆盖字段在白名单与安全上限内。
- [ ] 失败、超时、取消路径统一回 `idel`，无泄漏、无悬垂引用。
- [ ] `task_status` 与退出码与现有约定一致。
- [ ] `tasks_core` 链接行无 Qt；Qt 实现只在 `tasks_console_ui`。
- [ ] 新增 Step 有 validate 测试，新增 Module 有单元测试。
- [ ] 仿真回归基线通过，关键日志与重构前一致。

## 附录 A：Step 接口参考（现状基线）

现有实现见 `src/tasks/executor/step_handler.hpp`：`descriptor()` 自描述类型属性，
`validate()` 完成语义校验并允许补全默认值，`run()` 返回 `StepResult`；
失败回退与日志由 `TaskExecutor` 统一处理。迁移到 `task_manager/` 后保持该接口形状，
新增字段白名单与超时/取消约定（见 4.2）。

## 附录 B：Module 首个落地样板

`MotionVerifier` 已具备四种验收原语（关节残差、位置残差、四元数夹角、工具轴误差），
但当前尚未被任何 Step 调用。迁移阶段一应优先将 `joint_motion`、`position_motion`、
`box_motion` 中重复的残差计算替换为 `MotionVerifier` 调用，作为 Module 规范的
首个落地样板与单测对象。