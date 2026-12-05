# ab_axis_tolerance

## 用途
5 维角容差 A/B 复核。

## 命令

```bash
./build/arm_controller/ik_solve --axis --accept-axis 1 <urdf> <t0..t5> <s0..s5>
./build/arm_controller/ik_solve --axis <urdf> <t0..t5> <s0..s5>
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `--accept-axis` | 严格 1 |
| `--axis` | 启用工具轴 |
| `URDF` | model/robotic_arm.urdf |

## 通过判据

- 严格 Unreachable，默认 Converged+relaxed；ik_err 相同。

## 失败信号

- 换 URDF 未重算目标；拿端到端通过冒充 A/B。
