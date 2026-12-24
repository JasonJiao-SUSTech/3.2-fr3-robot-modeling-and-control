#!/usr/bin/env python3
"""生成报告中所需的所有公式图片和补充实验图片。"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import rcParams

rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans", "Arial"],
    "font.size": 12,
    "figure.dpi": 150,
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
    "text.usetex": False,
})

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_FORMULA_DIR = os.path.join(_SCRIPT_DIR, "M3_report", "formulas")
os.makedirs(_FORMULA_DIR, exist_ok=True)

def save_figure(fig, name):
    for fmt in ["png", "svg"]:
        fp = os.path.join(_FORMULA_DIR, f"{name}.{fmt}")
        fig.savefig(fp, format=fmt, dpi=300 if fmt == "png" else None)
    plt.close(fig)
    print(f"  [OK] {name}.png / {name}.svg")

def formula_figure(text_lines, name, figsize=None):
    """创建包含 LaTeX 公式的图片."""
    if figsize is None:
        figsize = (8, 1.2 + 0.45 * len(text_lines))
    fig, ax = plt.subplots(figsize=figsize)
    ax.axis("off")
    y = 0.95
    for line in text_lines:
        ax.text(0.05, y, line, transform=ax.transAxes, fontsize=14,
                verticalalignment="top", family="monospace",
                bbox=dict(boxstyle="round,pad=0.3", facecolor="white", alpha=0.9))
        y -= 0.9 / max(len(text_lines), 1)
    save_figure(fig, name)

# =========================================================================
# 公式图片
# =========================================================================

# 1. 五次多项式及边界条件
formula_figure([
    r"Quintic polynomial:",
    r"$q(t) = a_0 + a_1t + a_2t^2 + a_3t^3 + a_4t^4 + a_5t^5$",
    r"",
    r"Boundary conditions:",
    r"$q(0)=q_0,\ \dot{q}(0)=\dot{q}_0,\ \ddot{q}(0)=0$",
    r"$q(T)=q_f,\ \dot{q}(T)=\dot{q}_f,\ \ddot{q}(T)=0$",
], "quintic_polynomial", figsize=(8, 2.8))

# 2. LSPB 分段表达式
formula_figure([
    r"LSPB (Trapezoidal Velocity Profile):",
    r"$t_b = T/3,\ v_c = 1.5\cdot(q_f-q_0)/T,\ a = v_c/t_b$",
    r"",
    r"$q(t) = \begin{cases} q_0 + \frac{1}{2}at^2, & 0 \le t \le t_b \\",
    r"q_0 + a t_b(t - t_b/2), & t_b < t \le T - t_b \\",
    r"q_f - \frac{1}{2}a(T-t)^2, & T - t_b < t \le T \end{cases}$",
], "lspb", figsize=(8, 2.8))

# 3. 笛卡尔位置插值
formula_figure([
    r"Cartesian position interpolation:",
    r"$p(t) = p_0 + s(\tau) \cdot (p_1 - p_0),\quad \tau = t/T$",
], "cartesian_position", figsize=(8, 1.5))

# 4. SLERP
formula_figure([
    r"SLERP (Spherical Linear Interpolation):",
    r"$R(t) = \mathrm{SLERP}\left(R_0,\ R_1,\ s(\tau)\right)$",
    r"",
    r"$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$  (quintic time scaling)",
], "slerp", figsize=(8, 2.1))

# 5. 五次时间缩放
formula_figure([
    r"Quintic time scaling $s(\tau)$:",
    r"$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$",
    r"$\dot{s}(\tau) = (30\tau^2 - 60\tau^3 + 30\tau^4) / T$",
    r"$\ddot{s}(\tau) = (60\tau - 180\tau^2 + 120\tau^3) / T^2$",
    r"",
    r"Properties: $s(0)=0,\ s(1)=1,\ \dot{s}(0)=\dot{s}(1)=\ddot{s}(0)=\ddot{s}(1)=0$",
], "quintic_time_scaling", figsize=(8, 2.8))

# 6. B 样条表达式
formula_figure([
    r"B-spline joint trajectory:",
    r"$q(t) = \sum_{i=0}^{N-1} N_{i,k}(t)\, P_i$",
    r"",
    r"$k = \min(3, N-1)$ (degree clamped by waypoint count)",
    r"$P_i$: IK solutions at waypoints,  $N_{i,k}(t)$: B-spline basis functions",
], "bspline", figsize=(8, 2.5))

# 7. 线段正交偏差
formula_figure([
    r"Orthogonal deviation to ideal line segment:",
    r"$\hat{u} = \mathrm{clip}\!\left(\frac{(p-p_0)^{\!\top}\!v}{v^{\!\top}\!v},\ 0,\ 1\right),\quad v = p_1 - p_0$",
    r"$d(p) = \|p - (p_0 + \hat{u}\,v)\|_2$",
], "orthogonal_deviation", figsize=(8, 1.9))

# 8. RMSE
formula_figure([
    r"Root Mean Square Error:",
    r"$d_{\mathrm{RMSE}} = \sqrt{\frac{1}{M}\sum_{i=1}^{M} d_i^2}$",
    r"",
    r"Additional metrics: $d_{\max} = \max_i d_i,\quad d_{\mathrm{mean}} = \frac{1}{M}\sum d_i,\quad d_{\mathrm{P95}} = \mathrm{percentile}(\{d_i\}, 95)$",
], "rmse", figsize=(8, 2.2))

# 9. 姿态测地角
formula_figure([
    r"Orientation geodesic error:",
    r"$e_R = \cos^{-1}\!\left(\frac{\mathrm{tr}(R_d^{\top} R) - 1}{2}\right)$",
    r"",
    r"$R_d$: desired (SLERP) orientation,  $R$: actual (FK) orientation",
], "orientation_error", figsize=(8, 1.9))

print("公式图片生成完毕。")

# =========================================================================
# 补充: 速度与加速度曲线对比图
# =========================================================================
_FIG_DIR = os.path.join(_SCRIPT_DIR, "M3_report", "figures")
os.makedirs(_FIG_DIR, exist_ok=True)

# 导入 M3 模块
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from trajectory import (
    QuinticJointTrajectory, LSPBJointTrajectory,
    BSplineJointTrajectory, CartesianTrajectory
)
from kinematics import forward_kinematics as fk_link7, dh_transform as _dh_transform
from dh_params import FLANGE_DH
import utils

def dh_transform_local(a, d, alpha, theta):
    return _dh_transform(a, d, alpha, theta)

# 与主实验相同的起止构型
q_start = np.array([0.0, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78])
q_end   = np.array([0.5, -0.2, 0.3, -1.5, 0.2, 1.0, 0.5])
duration = 2.0

def fk_flange(q):
    T = fk_link7(q)
    a, d, alpha, _ = FLANGE_DH
    return T @ dh_transform_local(a, d, alpha, 0.0)

T_start = fk_flange(q_start)
T_end = fk_flange(q_end)

# 辅助: B 样条路径点 (N=5 IK 解)
q_mid = np.array([0.25, -0.49, 0.15, -1.925, 0.1, 1.285, 0.64])
q_far = np.array([0.375, -0.345, 0.225, -1.712, 0.15, 1.142, 0.57])
q_close = np.array([0.125, -0.635, 0.075, -2.138, 0.05, 1.428, 0.71])
wp = np.array([q_start, q_mid, q_far, q_close, q_end])
wp_times = np.linspace(0, duration, 5)

# 生成轨迹
traj_quintic = QuinticJointTrajectory(q_start, q_end, duration)
traj_lspb = LSPBJointTrajectory(q_start, q_end, duration)
traj_bspline = BSplineJointTrajectory(wp, wp_times, k=3)
traj_cart = CartesianTrajectory(T_start, T_end, duration)

t_vals = np.linspace(0, duration, 200)

# ===== 速度曲线 =====
fig, axes = plt.subplots(2, 3, figsize=(16, 10))
joint_names = [f"J{i+1}" for i in range(7)]
colors = plt.cm.tab10(np.linspace(0, 1, 7))

# Quintic dq
for j in range(7):
    dq = np.array([traj_quintic(t)["dq"][j] for t in t_vals])
    axes[0, 0].plot(t_vals, dq, color=colors[j], label=joint_names[j], linewidth=1.2)
axes[0, 0].set_title("Quintic Polynomial — Joint Velocities")
axes[0, 0].set_xlabel("Time / s"); axes[0, 0].set_ylabel("$\dot{q}$ / (rad/s)")
axes[0, 0].legend(fontsize=7, ncol=4); axes[0, 0].grid(True, alpha=0.3)

# LSPB dq
for j in range(7):
    dq = np.array([traj_lspb(t)["dq"][j] for t in t_vals])
    axes[0, 1].plot(t_vals, dq, color=colors[j], linewidth=1.2)
axes[0, 1].set_title("LSPB — Joint Velocities")
axes[0, 1].set_xlabel("Time / s"); axes[0, 1].set_ylabel("$\dot{q}$ / (rad/s)")
axes[0, 1].grid(True, alpha=0.3)

# B-spline dq
for j in range(7):
    dq = np.array([traj_bspline(t)["dq"][j] for t in t_vals])
    axes[0, 2].plot(t_vals, dq, color=colors[j], linewidth=1.2)
axes[0, 2].set_title("B-Spline ($k=3$, $N=5$) — Joint Velocities")
axes[0, 2].set_xlabel("Time / s"); axes[0, 2].set_ylabel("$\dot{q}$ / (rad/s)")
axes[0, 2].grid(True, alpha=0.3)

# Cartesian linear speed
v_norms = np.array([np.linalg.norm(traj_cart(t)["twist"][:3]) for t in t_vals])
axes[1, 0].plot(t_vals, v_norms, 'b-', linewidth=2)
axes[1, 0].set_title("Cartesian — Linear Speed")
axes[1, 0].set_xlabel("Time / s"); axes[1, 0].set_ylabel("$\|v\|$ / (m/s)")
axes[1, 0].grid(True, alpha=0.3)

# Joint 1 velocity comparison
dq1_quintic = np.array([traj_quintic(t)["dq"][0] for t in t_vals])
dq1_lspb = np.array([traj_lspb(t)["dq"][0] for t in t_vals])
dq1_bspline = np.array([traj_bspline(t)["dq"][0] for t in t_vals])
axes[1, 1].plot(t_vals, dq1_quintic, 'b-', label="Quintic", linewidth=1.5)
axes[1, 1].plot(t_vals, dq1_lspb, 'r--', label="LSPB", linewidth=1.5)
axes[1, 1].plot(t_vals, dq1_bspline, 'g-.', label="B-Spline", linewidth=1.5)
axes[1, 1].set_title("Joint 1 Velocity Comparison")
axes[1, 1].set_xlabel("Time / s"); axes[1, 1].set_ylabel("$\dot{q}_1$ / (rad/s)")
axes[1, 1].legend(); axes[1, 1].grid(True, alpha=0.3)

# Empty subplot
axes[1, 2].axis("off")

fig.suptitle("Velocity Profiles of Different Trajectory Methods", fontsize=14, y=1.01)
for fmt in ["svg", "png"]:
    fig.savefig(os.path.join(_FIG_DIR, f"velocity_profiles.{fmt}"),
                format=fmt, dpi=300 if fmt == "png" else None)
plt.close(fig)
print("  [OK] velocity_profiles.svg / velocity_profiles.png")

# ===== 加速度曲线 =====
fig, axes = plt.subplots(2, 3, figsize=(16, 10))

# Quintic ddq
for j in range(7):
    ddq = np.array([traj_quintic(t)["ddq"][j] for t in t_vals])
    axes[0, 0].plot(t_vals, ddq, color=colors[j], linewidth=1.2)
axes[0, 0].set_title("Quintic Polynomial — Joint Accelerations")
axes[0, 0].set_xlabel("Time / s"); axes[0, 0].set_ylabel("$\ddot{q}$ / (rad/s$^2$)")
axes[0, 0].grid(True, alpha=0.3)

# LSPB ddq
for j in range(7):
    ddq = np.array([traj_lspb(t)["ddq"][j] for t in t_vals])
    axes[0, 1].plot(t_vals, ddq, color=colors[j], linewidth=1.2)
axes[0, 1].set_title("LSPB — Joint Accelerations (note step discontinuities)")
axes[0, 1].set_xlabel("Time / s"); axes[0, 1].set_ylabel("$\ddot{q}$ / (rad/s$^2$)")
axes[0, 1].grid(True, alpha=0.3)

# B-spline ddq
for j in range(7):
    ddq = np.array([traj_bspline(t)["ddq"][j] for t in t_vals])
    axes[0, 2].plot(t_vals, ddq, color=colors[j], linewidth=1.2)
axes[0, 2].set_title("B-Spline ($k=3$, $N=5$) — Joint Accelerations")
axes[0, 2].set_xlabel("Time / s"); axes[0, 2].set_ylabel("$\ddot{q}$ / (rad/s$^2$)")
axes[0, 2].grid(True, alpha=0.3)

# Cartesian linear acceleration
a_norms = np.array([np.linalg.norm(traj_cart(t)["acc"][:3]) for t in t_vals])
axes[1, 0].plot(t_vals, a_norms, 'b-', linewidth=2)
axes[1, 0].set_title("Cartesian — Linear Acceleration")
axes[1, 0].set_xlabel("Time / s"); axes[1, 0].set_ylabel("$\|a\|$ / (m/s$^2$)")
axes[1, 0].grid(True, alpha=0.3)

# Joint 1 acceleration comparison
ddq1_quintic = np.array([traj_quintic(t)["ddq"][0] for t in t_vals])
ddq1_lspb = np.array([traj_lspb(t)["ddq"][0] for t in t_vals])
ddq1_bspline = np.array([traj_bspline(t)["ddq"][0] for t in t_vals])
axes[1, 1].plot(t_vals, ddq1_quintic, 'b-', label="Quintic", linewidth=1.5)
axes[1, 1].plot(t_vals, ddq1_lspb, 'r--', label="LSPB", linewidth=1.5)
axes[1, 1].plot(t_vals, ddq1_bspline, 'g-.', label="B-Spline", linewidth=1.5)
axes[1, 1].set_title("Joint 1 Acceleration Comparison")
axes[1, 1].set_xlabel("Time / s"); axes[1, 1].set_ylabel("$\ddot{q}_1$ / (rad/s$^2$)")
axes[1, 1].legend(); axes[1, 1].grid(True, alpha=0.3)

axes[1, 2].axis("off")

fig.suptitle("Acceleration Profiles of Different Trajectory Methods", fontsize=14, y=1.01)
for fmt in ["svg", "png"]:
    fig.savefig(os.path.join(_FIG_DIR, f"acceleration_profiles.{fmt}"),
                format=fmt, dpi=300 if fmt == "png" else None)
plt.close(fig)
print("  [OK] acceleration_profiles.svg / acceleration_profiles.png")

# ===== 实验流程框图 =====
fig, ax = plt.subplots(figsize=(10, 4))
ax.set_xlim(0, 10); ax.set_ylim(0, 5)
ax.axis("off")

boxes = [
    (0.5, 3.5, "Start/End\nFlange Poses", "#e8f5e9"),
    (2.5, 3.5, "Generate N Cartesian\nWaypoints\n(Linear + SLERP)", "#e3f2fd"),
    (5.0, 3.5, "DLS IK\nper Waypoint\n(Warm Start)", "#fff3e0"),
    (7.5, 3.5, "Joint\nB-Spline", "#fce4ec"),
    (9.5, 3.5, "FK\nHigh-Density\nSampling", "#f3e5f5"),
    (7.0, 1.0, "Path Deviation\n+ Timing\nStatistics", "#eceff1"),
]

for x, y, text, color in boxes:
    rect = plt.Rectangle((x-1.0, y-0.7), 2.0, 1.4, fill=True, facecolor=color,
                           edgecolor="black", linewidth=1.5, alpha=0.85)
    ax.add_patch(rect)
    ax.text(x, y, text, ha="center", va="center", fontsize=9, fontweight="bold")

# 箭头
arrow_positions = [(2.5, 3.0), (4.5, 3.0), (6.5, 3.0), (8.5, 3.0), (8.5, 2.3)]
for ax_pos, ay_pos in arrow_positions:
    ax.annotate("", xy=(ax_pos+0.4, ay_pos+0.5), xytext=(ax_pos-0.4, ay_pos+0.5),
                arrowprops=dict(arrowstyle="->", lw=2, color="gray"))
# 向下箭头到统计
ax.annotate("", xy=(7.0, 1.7), xytext=(7.0, 2.8),
            arrowprops=dict(arrowstyle="->", lw=2, color="gray"))

ax.set_title("Experiment Pipeline: Waypoint Density Evaluation", fontsize=13, fontweight="bold", y=0.98)

for fmt in ["svg", "png"]:
    fig.savefig(os.path.join(_FIG_DIR, f"trajectory_pipeline.{fmt}"),
                format=fmt, dpi=300 if fmt == "png" else None)
plt.close(fig)
print("  [OK] trajectory_pipeline.svg / trajectory_pipeline.png")

print("\n所有图片生成完毕。")
