# admittance_demo

## 用途
四轴导纳保持演示（需外力脚本）。

## 命令

```bash
python3 src/launch_pack/tools/admittance_demo_check.py --mode admittance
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
| 3 | `admittance_move` | duration 25.0, offset [0,0,0] |

## 判据

- 通过：验收入口退出码 0。
- 失败信号：无外力时轨迹被判为没执行。

[返回 05 索引](../README.md)。
