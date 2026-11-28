# base_ff_hold A/B 验收报告

- baseline: `ab_gain0p00.json`（本轮 run_id `gain0p00`）
- feedforward: `ab_gain1p50.json`（本轮 run_id `gain1p50`）
- baseline run_id: `gain0p00`，feedforward run_id: `gain1p50`
- 判据: 四项相对改善均 >= 50%

| 指标 | 基线 (gain=0.00) | 前馈 (gain=1.50) | 相对改善 | 判定 |
|---|---:|---:|---:|:---:|
| 位置峰值 | 4.6175 mm | 1.5995 mm | 65.4% | PASS |
| 位置 RMS | 1.9827 mm | 0.3565 mm | 82.0% | PASS |
| 姿态峰值 | 0.6551 deg | 0.3156 deg | 51.8% | PASS |
| 姿态 RMS | 0.2520 deg | 0.0869 deg | 65.5% | PASS |

- **结论: PASS**

## 运行质量

| 项目 | 基线 | 前馈 |
|---|---:|---:|
| 样本数 | 12988 | 12966 |
| 基座状态有效率 | 100.0% | 100.0% |
| 前馈有效占比 | 100.0% | 100.0% |
| 基座加速度峰值 (m/s²) | 0.750 | 0.750 |
