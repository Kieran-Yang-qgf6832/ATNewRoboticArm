# 任务层架构规范文档
这个文档是任务层的重构规范。

## 职责定义
1. Task：指具体的任务，比如现有任务层中的 handover_collision_pose 等。
2. Step：指完成 task 需要用到的具体步骤，比如现在任务层中的 ox_move 等。
3. Module：指多个 step 共用的模块。包括但不限于现在项目 veriy 文件夹下的残差验收等。
4. Adapter：通信适配，负责任务层和控制器和外部的通信。
5. TaskContext：task 级的数据共享，用于在同一个 Task 中，在不同 Step 中共享数据。

## 文件组织
### Step
不同的 Step 放到不同的子文件夹中，包含各个 Step 的默认配置文件（容差等）。所有 Step 统一接口。
### Task
文件夹下 以类似现在的 yaml/xml 格式设计 Task，单文件书写 Task。Task 内复用 Step 并允许覆盖 Step 的配置（执行时间、容差等）。Task 的根目录有 Task Manager，负责注册和管理 Task。Task Manager 创建 Module 实例并注入 Step 。
### Module
提供 Step 可复用的能力。统一的 TF 查询功能作为可复用功能放到这里而不是 Adapter。根据资源生命周期决定 Module 的创建时机，不一定所有的 Module 都由 Task 创建（这一点和 Task 中说的 Task Manager 创建 Module 并不冲突，这是根据不同 Module 的实际情况做的策略调整）。
### Adapter
内部分为与控制器之间的通信和与外部通信两个子文件夹。与外部通信文件夹中设置不同 Task 的子文件（如果有）。
### TaskContext
按领域分类共享数据文件。
### UI
内部按照 Task 设置子文件夹，实现不同 Task 的 UI 交互。如果 Task 没有 UI，则不用创建子文件夹。