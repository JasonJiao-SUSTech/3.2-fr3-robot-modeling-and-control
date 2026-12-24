# 机器人建模与控制：FR3 机械臂仿真与课程归档 / Robot Modeling and Control

南方科技大学大三下 **机器人建模与控制（Robot Modeling and Control）** 完整课程仓库。核心项目为基于 **MuJoCo + Python** 从零构建的 **Franka Research 3 (FR3, 7-DOF + Franka Hand)** 机械臂建模、逆运动学、轨迹规划、动力学控制与积木堆叠仿真系统（支持竖直三块堆叠与金字塔堆叠），同时包含 **M3 轨迹规划专题报告与实验数据**、**汇报 PPT / 讲稿 / 总结** 及 **课程作业与 MATLAB 仿真脚本**。

> **English Overview**  
> Complete course repository for **Robot Modeling and Control** at SUSTech (Year 3, Semester 2). The flagship project (`fr3-stacking/`) builds a pure-simulation Franka Research 3 (7-DOF + Franka Hand) stacking system in MuJoCo + Python covering kinematics (M1), inverse kinematics (M2), trajectory planning (M3), controllers (M4), simulation environment (M5), and task pipelines (M6). It also archives the M3 trajectory planning report, presentation decks, problem sets, and MATLAB scripts.

## 仓库结构 / Repository Structure

```text
Y3S2_Robot-Modeling-and-Control/
├── fr3-stacking/              # FR3 7-DOF 机械臂 MuJoCo 仿真堆叠完整工程
│   ├── M1/                    # 正运动学、雅可比、重力项与可操作度椭球
│   ├── M2/                    # 逆运动学（PINV / DLS）与零空间优化
│   ├── M3/                    # 轨迹规划（五次多项式 / LSPB / B 样条 / 笛卡尔直线 + SLERP / 在线避障）
│   ├── M4/                    # 控制器（PD + 重力补偿、计算力矩、笛卡尔阻抗）
│   ├── M5/                    # MuJoCo 仿真环境、场景常量与数据记录器
│   ├── M6/                    # 三块竖直堆叠与金字塔堆叠任务流水线
│   ├── assets/                # FR3 MJCF 模型 XML 与网格资源
│   ├── experiments/           # 批量评测、对比实验、绘图与截图录屏脚本
│   ├── docs/                  # 接口规范（INTERFACE_SPEC.md）与系统总结（fr3_summary.md）
│   └── requirements.txt       # Python 依赖清单
├── m3-trajectory-report/      # M3 轨迹规划专题实验（路径点密度评估、图表、公式矢量图）
│   ├── sections/              # 报告章节 Markdown
│   ├── code/                  # 评测与绘图脚本
│   ├── data/                  # 实验原始数据（CSV / NPZ）
│   ├── figures/               # 实验结果图（PNG / SVG）
│   └── formulas/              # 公式图（PNG / SVG）
├── presentations/             # 开题/结题汇报 PPT、讲稿与个人总结
└── homework/                  # 课程作业与 MATLAB 仿真
    ├── matlab-double-pendulum/# 双摆动力学衍生与动画仿真 MATLAB 代码
    ├── matlab-scripts/        # 动力学推导与三次多项式轨迹规划脚本
    ├── submissions/           # 个人提交作业文档
    └── problem-sets/          # 课程习题集（2025 参考题与 2026 题目）
```

## 快速运行 FR3 仿真 / Quick Start

本项目为纯仿真工程，无需真机硬件：

```bash
cd fr3-stacking
pip install -r requirements.txt
pytest
```

运行堆叠任务与评测示例：

```bash
# 竖直三块堆叠
python -m experiments.run_stacking

# 下二上一金字塔堆叠
python -m experiments.run_pyramid
```

## 主要文档索引 / Key Documents

- `fr3-stacking/docs/INTERFACE_SPEC.md` — M1–M6 模块间统一接口规范（v5）
- `fr3-stacking/docs/fr3_summary.md` — FR3 仿真控制系统完整技术总结与实验分析
- `m3-trajectory-report/sections/` — M3 轨迹规划与笛卡尔路径点密度实验报告章节
- `presentations/` — 开题汇报、结题汇报 PPT、讲稿与个人总结 PDF
