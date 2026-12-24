# M3 轨迹规划 — jzc 报告交付物

## 文件清单

```
M3_report/
├── README.md                              ← 本文件
├── section_1_4.md                         ← 第 1.4 节正文：轨迹规划
├── section_3_2.md                         ← 第 3.2 节正文：笛卡尔路径点密度实验
├── code/
│   └── evaluate_cartesian_waypoint_density.py  ← 独立实验脚本
├── formulas/
│   ├── quintic_polynomial.{png,svg}       ← 五次多项式 + 边界条件
│   ├── lspb.{png,svg}                     ← LSPB 分段表达式
│   ├── cartesian_position.{png,svg}       ← 笛卡尔位置插值
│   ├── slerp.{png,svg}                    ← SLERP + 五次时间缩放
│   ├── quintic_time_scaling.{png,svg}     ← 五次时间缩放律
│   ├── bspline.{png,svg}                  ← B 样条表达式
│   ├── orthogonal_deviation.{png,svg}     ← 线段正交偏差
│   ├── rmse.{png,svg}                     ← RMSE 及统计量
│   └── orientation_error.{png,svg}        ← 姿态测地角误差
├── figures/
│   ├── trajectory_pipeline.{svg,png}      ← 实验流程框图
│   ├── velocity_profiles.{svg,png}        ← 四种方法速度曲线对比
│   ├── acceleration_profiles.{svg,png}    ← 四种方法加速度曲线对比
│   ├── waypoint_density_paths.{svg,png}   ← 图 1：不同 N 末端空间路径
│   ├── waypoint_density_deviation.{svg,png} ← 图 2：正交偏差曲线
│   └── waypoint_density_tradeoff.{svg,png}  ← 图 3：精度-开销折中图
└── data/
    ├── waypoint_density_summary.csv       ← 主实验汇总表
    ├── waypoint_density_trials.csv        ← 30 次计时重复明细
    ├── waypoint_density_paths.npz         ← 高密度采样路径数据
    └── waypoint_density_fixed_k3.csv      ← 固定 k=3 辅助实验汇总
```

## 运行环境

- Python 3.12
- NumPy, SciPy, matplotlib
- 操作系统：Windows 11
- CPU：Intel Core i7-13620H
- **不需要 MuJoCo**——实验仅使用正运动学、IK 和 B 样条，均为纯 Python/NumPy 计算。

## 复现命令

```bash
cd M3/
python evaluate_cartesian_waypoint_density.py
```

脚本将自动：
1. 执行 $N \in \{2,3,5,9\}$ 主实验（含 31 次计时重复，第 0 次预热）
2. 执行 $N \in \{4,5,7,9\}$ 固定 $k=3$ 辅助实验
3. 输出 `data/` 下的 CSV 和 NPZ
4. 输出 `figures/` 下的 SVG 和 300 dpi PNG

## 实验配置

| 参数 | 值 |
|---|---|
| 起止关节角 | `q_start = [0.0, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78]` |
|  | `q_end = [0.5, -0.2, 0.3, -1.5, 0.2, 1.0, 0.5]` |
| 总时长 | 2.0 s |
| FK 末端 | Flange（fr3_link7 + 法兰盘偏移） |
| IK 方法 | DLS (Damped Least Squares) |
| IK 参数 | max_iter=800, tol_pos=5e-4 m, tol_rot=5e-3 rad, damping=0.08, step_scale=0.45 |
| 笛卡尔路径点 | 位置线性插值 + 姿态 SLERP，均匀几何参数 $u_j = j/(N-1)$ |
| 关节 B 样条 | k = min(3, N-1)，SciPy `make_interp_spline` |
| 高密度采样 | 1001 均匀时间点 |
| 偏差度量 | 到理想线段的正交距离（非同时刻欧氏距离） |
| 计时方法 | `time.perf_counter()`，31 次（1 预热 + 30 正式），报告中取中位数 |

## 主要结果

| $N$ | $k$ | $d_{\max}$ /mm | $d_{\text{RMSE}}$ /mm | IK 总耗时 (med.) /ms | 总规划 (med.) /ms |
|:---:|:---:|:---:|:---:|:---:|:---:|
| 2 | 1 | 43.03 | 31.11 | 4.44 | 4.71 |
| 3 | 2 | 3.14 | 2.05 | 7.49 | 8.12 |
| 5 | 3 | 0.39 | 0.31 | 13.41 | 14.36 |
| 9 | 3 | 0.45 | 0.31 | 22.75 | 24.33 |

- 偏差不随 $N$ 严格单调：$N=9$ 的 $d_{\max}$ 略高于 $N=5$
- $N=5$ 在当前案例中给出较优精度-开销折中
- 所有 $N$ 下 IK 均 100% 收敛
- 姿态误差所有 $N \ge 3$ 下均 $< 1^\circ$

## 代码修改说明

相比原始 M3 代码，本实验脚本及结果基于以下修正：

1. **B 样条 $\ddot{q}$ 返回 shape 修正**：原代码在 $k < 3$ 时每个关节返回 `np.zeros(7)` 导致 `ddq.shape == (7,7)`，已修正为 `k >= 2` 时使用 `derivative(2)`，`k < 2` 时返回 `np.zeros(7, dtype=np.float64)`。
2. **B 样条注释修正**：原注释"min-jerk with k=5"与实际默认值 `k=3` 不符，已更正。
3. **导入路径修正**：`trajectory.py` 中的 `import M5.utils as utils` 已改为 `import utils`。

修正后的 `trajectory.py` 位于 `M3/trajectory.py`。

## 图片说明

- 所有绘图同时提供 SVG（xwy 优先在 Word 中插入）和 300 dpi PNG（兼容性备用）。
- 图题由 xwy 在 Word 中统一添加，图片中不烧录长图题。
- 坐标轴已包含量名称和单位。
