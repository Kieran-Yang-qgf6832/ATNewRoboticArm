# teach_demo

## 用途
四轴拖动示教演示（仅仿真）。

## 命令

```bash
python3 src/launch_pack/tools/admittance_demo_check.py --mode teach
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| 无额外覆盖 | — |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready |
| 3 | `idel` | 无 |
| 4 | `teach` | duration 12.0 |

## 判据

- 通过：验收入口退出码 0；teach 回 idel。
- 失败信号：漏第 3 步 idel。

[返回 05 索引](../README.md)。
