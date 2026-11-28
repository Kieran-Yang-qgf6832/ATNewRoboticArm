# idel_ff A/B 验收报告

- baseline: `/tmp/idel_ff_ab_fixed/20261127-202525/gain0/ab_gain0p00.json`
- feedforward: `/tmp/idel_ff_ab_fixed/20261127-202525/gain1/ab_gain1p50.json`
- baseline run_id: `gain0p00`，feedforward run_id: `gain1p50`
- 判据: 四项相对改善均 >= 50%

| 指标 | 基线 (gain=0.00) | 前馈 (gain=1.50) | 相对改善 | 判定 |
|---|---:|---:|---:|:---:|
| 位置峰值 | 4.7344 mm | 1.8838 mm | 60.2% | PASS |
| 位置 RMS | 2.0990 mm | 0.4983 mm | 76.3% | PASS |
| 姿态峰值 | 0.6616 deg | 0.2771 deg | 58.1% | PASS |
| 姿态 RMS | 0.2578 deg | 0.0560 deg | 78.3% | PASS |

- **结论: PASS**

## 运行质量

| 项目 | 基线 | 前馈 |
|---|---:|---:|
| 样本数 | 12999 | 12999 |
| 基座状态有效率 | 100.0% | 100.0% |
| 前馈有效占比 | 100.0% | 100.0% |
| 基座加速度峰值 (m/s²) | 0.750 | 0.750 |
