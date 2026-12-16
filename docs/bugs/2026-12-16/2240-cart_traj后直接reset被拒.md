# cart_traj 后直接 reset 被拒

- 日期：2026-12-16 22:40
- 严重度：中（块已放好，但任务收尾被判失败）
- 状态：已修（reset 前补 `idel`；任务两次 finished）
- 相关：[pick_back_place_front 序列](../../execute/05-任务层与序列/sequences/pick_back_place_front.md)、
  [reset step](../../execute/05-任务层与序列/steps/reset.md)

## 现象

`pick_back_place_front` 第一次跑通放置、释放和退开后，最后一步 `reset` 失败：

```
sequence 'pick_back_place_front' step #13 (line 27, type 'reset'): running
cannot start reset: arm_controller is in state 'cart_traj' instead of 'idel'
  (waited 0.5 s); wait for the previous task to finish or switch the controller back to idel
sequence 'pick_back_place_front' step #13 (line 27, type 'reset'):
  arm_controller is not in idel before a reset step
```

此时块已经在 `place_big` 上，但任务整体判 `failed` 并回 `idel`。

## 根因

- `ResetHandler` 的 `StepDescriptor.requires_idel = true`，`run_step_list` 在执行
  `reset` 前要求控制器处于 `idel`；
- 上一步 `cart_move`（`cart_traj` 状态）结束后，控制器的状态退出存在跟踪/收尾
  滞后，任务层紧接着 `reset` 时 `require_controller_idel` 等 0.5 s 仍看到
  `cart_traj`；
- 现有其它任务在 `cart_move` 之后都用 `idel` 作为最后一步，本任务最初漏写了
  这个过渡。

## 修复

在 `cart_move -x 0.10` 退开之后、`reset` 之前插入：

```yaml
- {type: idel}
- {type: reset}
- {type: idel}
```

`idel` 会显式等控制器进入 `idel` 并保持，再执行 `reset`；`reset` 完成后
自身回到 `idel`，最后再 `idel` 保持。

## 验证

- 日志顺序变为 `exp_state -> idel` → `exp_state -> reset` → `exp_state -> idel`；
- `task 'pick_back_place_front' finished`，不再出现
  `arm_controller is not in idel before a reset step`。