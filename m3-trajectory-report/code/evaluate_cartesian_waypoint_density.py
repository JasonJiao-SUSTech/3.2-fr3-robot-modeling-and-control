#!/usr/bin/env python3
"""
笛卡尔路径点密度对末端路径精度与规划开销的影响 —— 独立实验脚本
===================================================================
研究问题:
  当笛卡尔直线路径先离散为若干位姿路径点，再对每个路径点离线求 IK 并用
  关节 B 样条连接时，路径点数量如何影响实际末端路径相对理想直线的偏差
  和规划计算开销？

输出 (全部写入 M3_report/data/ 与 M3_report/figures/):
  - waypoint_density_trials.csv      每次计时重复的详细记录
  - waypoint_density_summary.csv     汇总统计
  - waypoint_density_paths.npz       高密度采样路径数据
  - waypoint_density_paths.{svg,png} 三维空间路径对比
  - waypoint_density_deviation.{svg,png} 正交偏差曲线
  - waypoint_density_tradeoff.{svg,png}  精度-开销折中图

运行环境: Python 3.10+ / NumPy / SciPy / matplotlib
运行命令: python evaluate_cartesian_waypoint_density.py
"""

import os, sys, time, copy, warnings
import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation as R, Slerp
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import rcParams

# =========================================================================
# 确保能从当前目录导入 M3 模块
# =========================================================================
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from kinematics import forward_kinematics as _fk_link7, jacobian
from dh_params import FR3_DH, FLANGE_DH
import utils

# =========================================================================
# 路径设置
# =========================================================================
_OUTPUT_DIR = os.path.join(_SCRIPT_DIR, "M3_report")
_DATA_DIR = os.path.join(_OUTPUT_DIR, "data")
_FIG_DIR = os.path.join(_OUTPUT_DIR, "figures")
for d in [_OUTPUT_DIR, _DATA_DIR, _FIG_DIR]:
    os.makedirs(d, exist_ok=True)

# =========================================================================
# matplotlib 全局设置
# =========================================================================
rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
    "font.size": 10,
    "axes.labelsize": 11,
    "axes.titlesize": 12,
    "legend.fontsize": 9,
    "figure.dpi": 150,
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.05,
})
plt.rcParams["text.usetex"] = False  # 使用内置 mathtext

# =========================================================================
# 辅助: 带 flange 的正运动学
# =========================================================================
def dh_transform(a, d, alpha, theta):
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st, 0, a],
        [st*ca, ct*ca, -sa, -d*sa],
        [st*sa, ct*sa, ca, d*ca],
        [0, 0, 0, 1]
    ])

def forward_kinematics_flange(q):
    """返回 flange 位姿 (fr3_link7 + 法兰盘偏移)."""
    T = _fk_link7(q)
    a, d, alpha, _ = FLANGE_DH
    T_flange = dh_transform(a, d, alpha, 0.0)
    return T @ T_flange

def jacobian_flange(q):
    """
    计算 flange 处的几何雅可比 (6x7).
    法兰盘偏移在 link7 末端 z 方向增加 0.107m.
    """
    J_link7 = jacobian(q)  # (6,7)
    T_link7 = _fk_link7(q)
    # flange 位置
    a, d_flange, alpha, _ = FLANGE_DH
    T_flange = dh_transform(a, d_flange, alpha, 0.0)
    p_link7 = T_link7[:3, 3]
    p_flange = (T_link7 @ T_flange)[:3, 3]
    r = p_flange - p_link7  # flange 相对 link7 的位移
    # 调整线速度部分: Jv_flange = Jv_link7 + skew(-r) @ Jw_link7
    Jv_link7 = J_link7[:3, :]
    Jw_link7 = J_link7[3:, :]
    rx, ry, rz = r
    skew_r = np.array([
        [0, -rz, ry],
        [rz, 0, -rx],
        [-ry, rx, 0]
    ])
    Jv_flange = Jv_link7 + skew_r @ Jw_link7
    return np.vstack([Jv_flange, Jw_link7])

# =========================================================================
# DLS 逆运动学求解器 (自包含, 不依赖 M2)
# =========================================================================
def _rotation_error(R_current, R_target):
    """旋转误差: 轴角向量 (world frame). R_err = R_target @ R_current^T"""
    R_err = R_target @ R_current.T
    return R.from_matrix(R_err).as_rotvec()

def inverse_kinematics_dls(
    target_pose,
    q_init,
    max_iter=800,
    tol_pos=5e-4,
    tol_rot=5e-3,
    damping=0.08,
    step_scale=0.45,
    joint_limits=None,
):
    """
    Damped Least Squares IK 求解器.

    Args:
        target_pose: 4x4 目标 flange 位姿 (world frame)
        q_init: (7,) 初始关节角
        max_iter: 最大迭代次数
        tol_pos: 位置收敛阈值 (m)
        tol_rot: 姿态收敛阈值 (rad)
        damping: 阻尼系数 λ
        step_scale: 步长缩放因子
        joint_limits: None 或 [(low, high)*7]

    Returns:
        q: (7,) 关节角
        info: dict
    """
    t_start = time.perf_counter()
    q = q_init.copy()
    converged, iters, pos_err, rot_err = False, 0, np.inf, np.inf

    for i in range(max_iter):
        T_curr = forward_kinematics_flange(q)
        # 位置误差
        e_pos = target_pose[:3, 3] - T_curr[:3, 3]
        # 旋转误差 (轴角)
        e_rot = _rotation_error(T_curr[:3, :3], target_pose[:3, :3])
        e_vec = np.concatenate([e_pos, e_rot])  # (6,)

        pos_err = float(np.linalg.norm(e_pos))
        rot_err = float(np.linalg.norm(e_rot))

        if pos_err < tol_pos and rot_err < tol_rot:
            converged = True
            iters = i + 1
            break

        J = jacobian_flange(q)  # (6, 7)
        # DLS: dq = J^T @ (J @ J^T + λ² I)^{-1} @ e
        JJT = J @ J.T  # (6, 6)
        lam_sq = damping ** 2
        dq = J.T @ np.linalg.solve(JJT + lam_sq * np.eye(6), e_vec)
        q = q + step_scale * dq

        if joint_limits is not None:
            for j in range(7):
                low, high = joint_limits[j]
                q[j] = np.clip(q[j], low, high)

        iters = i + 1

    t_elapsed = time.perf_counter() - t_start
    return q, {
        "converged": converged,
        "iters": iters,
        "pos_err": pos_err,
        "rot_err": rot_err,
        "time": t_elapsed,
    }

# =========================================================================
# 笛卡尔路径点生成 (位置线性 + 姿态 SLERP, 几何均匀参数)
# =========================================================================
def generate_cartesian_waypoints(T_start, T_end, N):
    """
    生成 N 个均匀分布的笛卡尔路径点 (包含起终点).

    Args:
        T_start, T_end: 4x4 flange 位姿
        N: 路径点数量 (>=2)

    Returns:
        waypoints: list of (4x4) 位姿矩阵
        u_values: (N,) 归一化参数
    """
    pos_start = T_start[:3, 3]
    pos_end = T_end[:3, 3]
    rot_start = R.from_matrix(T_start[:3, :3])
    rot_end = R.from_matrix(T_end[:3, :3])

    u_values = np.linspace(0.0, 1.0, N)
    waypoints = []

    for u in u_values:
        # 位置线性插值
        p = pos_start + u * (pos_end - pos_start)
        # 姿态 SLERP
        if u <= 0.0:
            rot = rot_start
        elif u >= 1.0:
            rot = rot_end
        else:
            slerp_obj = Slerp([0.0, 1.0], R.concatenate([rot_start, rot_end]))
            rot = slerp_obj([u])[0]
        T_wp = np.eye(4)
        T_wp[:3, :3] = rot.as_matrix()
        T_wp[:3, 3] = p
        waypoints.append(T_wp)

    return waypoints, u_values

# =========================================================================
# 正交偏差计算
# =========================================================================
def compute_orthogonal_deviation(positions, p_start, p_end):
    """
    计算每个位置点到理想线段的正交距离.

    Args:
        positions: (M, 3) 实际末端位置
        p_start, p_end: (3,) 线段起终点

    Returns:
        deviations: (M,) 正交距离
        u_hat: (M,) 在线段上的投影参数 (clipped to [0,1])
    """
    v = p_end - p_start
    v_norm_sq = np.dot(v, v)
    deviations = np.zeros(len(positions))
    u_hat = np.zeros(len(positions))

    for i, p in enumerate(positions):
        if v_norm_sq < 1e-12:
            deviations[i] = np.linalg.norm(p - p_start)
            u_hat[i] = 0.0
        else:
            u = np.dot(p - p_start, v) / v_norm_sq
            u = np.clip(u, 0.0, 1.0)
            u_hat[i] = u
            proj = p_start + u * v
            deviations[i] = np.linalg.norm(p - proj)

    return deviations, u_hat

def orientation_error_geodesic(R_actual, R_ideal):
    """测地角误差 (rad). R_actual, R_ideal 均为 scipy Rotation 对象."""
    R_err = (R_ideal * R_actual.inv()).as_matrix()
    trace_val = np.trace(R_err)
    cos_angle = np.clip((trace_val - 1.0) / 2.0, -1.0, 1.0)
    return np.arccos(cos_angle)

# =========================================================================
# 单次实验 (给定 N, 不重复计时)
# =========================================================================
def run_single_trial(N, T_start, T_end, q_start, duration, ik_params, n_samples=1001):
    """
    对给定的 N 执行一次完整实验 (路径精度确定性计算).

    Returns:
        result: dict 包含所有指标和中间数据
    """
    result = {"N": N}
    t_total_start = time.perf_counter()

    # --- Step 1: 生成笛卡尔路径点 ---
    t1 = time.perf_counter()
    waypoints_T, u_values = generate_cartesian_waypoints(T_start, T_end, N)
    t_waypoint_gen = time.perf_counter() - t1
    result["t_waypoint_gen"] = t_waypoint_gen

    # --- Step 2: 逐路径点 DLS IK (连续 warm start) ---
    ik_records = []
    q_seed = q_start.copy()
    t_ik_total = 0.0
    q_waypoints = np.zeros((N, 7))

    for j in range(N):
        q_sol, info = inverse_kinematics_dls(
            waypoints_T[j], q_seed, **ik_params
        )
        t_ik_total += info["time"]
        q_waypoints[j] = q_sol
        ik_records.append({
            "waypoint_idx": j,
            "u": float(u_values[j]),
            "converged": info["converged"],
            "iters": info["iters"],
            "pos_err": info["pos_err"],
            "rot_err": info["rot_err"],
            "time_ik": info["time"],
        })
        if info["converged"]:
            q_seed = q_sol.copy()
        # 未收敛时仍使用当前解作为下一路径点初值

    result["ik_records"] = ik_records
    result["ik_converged_count"] = sum(1 for r in ik_records if r["converged"])
    result["ik_total_time"] = t_ik_total
    result["q_waypoints"] = q_waypoints

    # --- Step 3: 构造关节 B 样条 ---
    t2 = time.perf_counter()
    times_wp = np.linspace(0.0, duration, N)
    # 使用 k=3 作为默认阶数 (实际会被 clamp 到 min(3, N-1))
    k_actual = min(3, N - 1)
    result["k_actual"] = k_actual

    # 为每个关节单独构建 B 样条
    splines = []
    for j in range(7):
        spl = make_interp_spline(times_wp, q_waypoints[:, j], k=k_actual)
        splines.append(spl)
    t_bspline = time.perf_counter() - t2
    result["t_bspline"] = t_bspline

    # --- Step 4: 高密度采样 + FK ---
    t_sample = np.linspace(0.0, duration, n_samples)
    positions_actual = np.zeros((n_samples, 3))
    orientations_actual = []
    q_samples = np.zeros((n_samples, 7))

    for i, t_val in enumerate(t_sample):
        q_i = np.array([float(spl(t_val)) for spl in splines])
        q_samples[i] = q_i
        T_i = forward_kinematics_flange(q_i)
        positions_actual[i] = T_i[:3, 3]
        orientations_actual.append(R.from_matrix(T_i[:3, :3]))

    result["q_samples"] = q_samples
    result["positions_actual"] = positions_actual

    # --- Step 5: 理想参考路径 (位置直线 + 姿态 SLERP) ---
    p_start = T_start[:3, 3]
    p_end = T_end[:3, 3]
    rot_start = R.from_matrix(T_start[:3, :3])
    rot_end = R.from_matrix(T_end[:3, :3])
    slerp_ref = Slerp([0.0, duration], R.concatenate([rot_start, rot_end]))

    # --- Step 6: 正交偏差 ---
    deviations, u_hat = compute_orthogonal_deviation(positions_actual, p_start, p_end)
    result["deviations"] = deviations
    result["u_hat"] = u_hat
    result["d_max"] = float(np.max(deviations))
    result["d_rmse"] = float(np.sqrt(np.mean(deviations ** 2)))
    result["d_mean"] = float(np.mean(deviations))
    result["d_p95"] = float(np.percentile(deviations, 95))
    result["d_start"] = float(np.linalg.norm(positions_actual[0] - p_start))
    result["d_end"] = float(np.linalg.norm(positions_actual[-1] - p_end))

    # --- Step 7: 姿态误差 ---
    rot_errors = np.zeros(n_samples)
    for i in range(n_samples):
        t_i = t_sample[i]
        rot_ideal = slerp_ref([t_i])[0]
        rot_errors[i] = orientation_error_geodesic(orientations_actual[i], rot_ideal)
    result["rot_errors"] = rot_errors
    result["rot_max_deg"] = float(np.max(rot_errors) * 180.0 / np.pi)
    result["rot_rmse_deg"] = float(np.sqrt(np.mean(rot_errors ** 2)) * 180.0 / np.pi)

    t_total = time.perf_counter() - t_total_start
    result["t_total"] = t_total

    return result

# =========================================================================
# 重复计时实验
# =========================================================================
def run_timing_repeats(N, T_start, T_end, q_start, duration, ik_params, n_repeats=31):
    """
    重复计时 N_repeats 次 (含 1 次预热).
    返回路径精度结果 (取最后一次) 和计时统计.
    """
    timings = {
        "t_waypoint_gen": [],
        "t_ik_total": [],
        "t_ik_per_point": [],
        "t_bspline": [],
        "t_total": [],
    }

    result = None
    for run_idx in range(n_repeats):
        t0 = time.perf_counter()

        waypoints_T, u_values = generate_cartesian_waypoints(T_start, T_end, N)
        t1 = time.perf_counter()

        q_seed = q_start.copy()
        t_ik_run = 0.0
        q_waypoints = np.zeros((N, 7))
        for j in range(N):
            q_sol, info = inverse_kinematics_dls(waypoints_T[j], q_seed, **ik_params)
            t_ik_run += info["time"]
            q_waypoints[j] = q_sol
            if info["converged"]:
                q_seed = q_sol.copy()

        t2 = time.perf_counter()
        times_wp = np.linspace(0.0, duration, N)
        k_actual = min(3, N - 1)
        splines = [make_interp_spline(times_wp, q_waypoints[:, j], k=k_actual) for j in range(7)]
        t3 = time.perf_counter()

        if run_idx >= 1:  # 跳过第 0 次预热
            timings["t_waypoint_gen"].append(t1 - t0)
            timings["t_ik_total"].append(t_ik_run)
            timings["t_ik_per_point"].append(t_ik_run / N)
            timings["t_bspline"].append(t3 - t2)
            timings["t_total"].append(t3 - t0)

        # 保留最后一次的完整结果用于精度分析
        if run_idx == n_repeats - 1:
            result = run_single_trial(N, T_start, T_end, q_start, duration, ik_params)

    # 统计
    timing_stats = {}
    for key, vals in timings.items():
        arr = np.array(vals) * 1000.0  # 转换为 ms
        timing_stats[f"{key}_mean_ms"] = float(np.mean(arr))
        timing_stats[f"{key}_median_ms"] = float(np.median(arr))
        timing_stats[f"{key}_p95_ms"] = float(np.percentile(arr, 95))
        timing_stats[f"{key}_max_ms"] = float(np.max(arr))

    return result, timing_stats, timings

# =========================================================================
# 固定三次样条辅助实验 (N=4,5,7,9, k=3)
# =========================================================================
def run_fixed_k3_trial(N, T_start, T_end, q_start, duration, ik_params, n_samples=1001):
    """固定 k=3 的辅助实验 (要求 N>=4)."""
    result = {"N": N, "k_actual": 3}

    waypoints_T, u_values = generate_cartesian_waypoints(T_start, T_end, N)

    q_seed = q_start.copy()
    t_ik_total = 0.0
    q_waypoints = np.zeros((N, 7))
    ik_ok = 0
    for j in range(N):
        q_sol, info = inverse_kinematics_dls(waypoints_T[j], q_seed, **ik_params)
        t_ik_total += info["time"]
        q_waypoints[j] = q_sol
        if info["converged"]:
            ik_ok += 1
            q_seed = q_sol.copy()

    result["ik_converged_count"] = ik_ok
    result["ik_total_time"] = t_ik_total

    times_wp = np.linspace(0.0, duration, N)
    splines = [make_interp_spline(times_wp, q_waypoints[:, j], k=3) for j in range(7)]

    t_sample = np.linspace(0.0, duration, n_samples)
    positions_actual = np.zeros((n_samples, 3))
    for i, t_val in enumerate(t_sample):
        q_i = np.array([float(spl(t_val)) for spl in splines])
        T_i = forward_kinematics_flange(q_i)
        positions_actual[i] = T_i[:3, 3]

    p_start = T_start[:3, 3]
    p_end = T_end[:3, 3]
    deviations, u_hat = compute_orthogonal_deviation(positions_actual, p_start, p_end)

    result["d_max"] = float(np.max(deviations))
    result["d_rmse"] = float(np.sqrt(np.mean(deviations ** 2)))
    result["d_mean"] = float(np.mean(deviations))
    result["d_p95"] = float(np.percentile(deviations, 95))
    result["deviations"] = deviations
    result["u_hat"] = u_hat
    result["positions_actual"] = positions_actual

    return result

# =========================================================================
# 绘图函数
# =========================================================================
def plot_3d_paths(results_main, T_start, T_end, filepath_svg, filepath_png):
    """图 1: 不同 N 下的末端空间路径."""
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111, projection='3d')

    p_start = T_start[:3, 3]
    p_end = T_end[:3, 3]

    # 理想直线
    ax.plot([p_start[0], p_end[0]], [p_start[1], p_end[1]], [p_start[2], p_end[2]],
            'k-', linewidth=3, label='Ideal straight line')

    colors = {2: '#e41a1c', 3: '#377eb8', 5: '#4daf4a', 9: '#984ea3'}
    markers = {2: 's', 3: '^', 5: 'o', 9: 'd'}
    linestyles = {2: '--', 3: '-.', 5: ':', 9: '-'}

    for r in results_main:
        N = r["N"]
        pos = r["positions_actual"]
        ax.plot(pos[:, 0], pos[:, 1], pos[:, 2],
                color=colors.get(N, 'gray'),
                linestyle=linestyles.get(N, '-'),
                linewidth=1.8,
                label=f'$N={N}$ ($k={r["k_actual"]}$)')
        # 标注路径点位置
        q_wp = r.get("q_waypoints")
        if q_wp is not None:
            wp_pos = np.array([forward_kinematics_flange(q_wp[j])[:3, 3] for j in range(N)])
            ax.scatter(wp_pos[:, 0], wp_pos[:, 1], wp_pos[:, 2],
                       marker=markers.get(N, 'o'), s=40,
                       color=colors.get(N, 'gray'), zorder=5)

    ax.scatter(p_start[0], p_start[1], p_start[2], color='black', s=120, marker='*', label='Start')
    ax.scatter(p_end[0], p_end[1], p_end[2], color='black', s=120, marker='X', label='End')

    ax.set_xlabel('$x$ / m')
    ax.set_ylabel('$y$ / m')
    ax.set_zlabel('$z$ / m')
    ax.set_title('End-effector paths under different waypoint counts')
    ax.legend(loc='best')

    for fmt, fp in [('svg', filepath_svg), ('png', filepath_png)]:
        fig.savefig(fp, format=fmt, dpi=300 if fmt == 'png' else None)
    plt.close(fig)

def plot_deviation_curves(results_main, filepath_svg, filepath_png):
    """图 2: 正交偏差随归一化路径进程变化."""
    fig, ax = plt.subplots(figsize=(8, 5))

    colors = {2: '#e41a1c', 3: '#377eb8', 5: '#4daf4a', 9: '#984ea3'}
    linestyles = {2: '--', 3: '-.', 5: ':', 9: '-'}

    for r in results_main:
        N = r["N"]
        u = r["u_hat"]
        d_mm = r["deviations"] * 1000.0
        ax.plot(u, d_mm, color=colors.get(N, 'gray'),
                linestyle=linestyles.get(N, '-'), linewidth=1.5,
                label=f'$N={N}$ ($k={r["k_actual"]}$)')
        # 标出最大偏差位置
        idx_max = np.argmax(d_mm)
        ax.scatter(u[idx_max], d_mm[idx_max], color=colors.get(N, 'gray'),
                   marker='x', s=60, zorder=5)

    ax.set_xlabel('Normalized path parameter $\\hat{u}$')
    ax.set_ylabel('Orthogonal deviation / mm')
    ax.set_title('Orthogonal deviation from ideal straight line')
    ax.legend(loc='best')
    ax.grid(True, alpha=0.3)

    for fmt, fp in [('svg', filepath_svg), ('png', filepath_png)]:
        fig.savefig(fp, format=fmt, dpi=300 if fmt == 'png' else None)
    plt.close(fig)

def plot_tradeoff(results_main, timing_stats_list, filepath_svg, filepath_png):
    """图 3: 路径精度与规划开销折中 (双子图)."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

    N_vals = [r["N"] for r in results_main]
    d_max_mm = [r["d_max"] * 1000.0 for r in results_main]
    d_rmse_mm = [r["d_rmse"] * 1000.0 for r in results_main]

    # 左图: 精度
    ax1.plot(N_vals, d_max_mm, 'o-', color='#e41a1c', linewidth=2, markersize=8, label='Max deviation')
    ax1.plot(N_vals, d_rmse_mm, 's--', color='#377eb8', linewidth=2, markersize=8, label='RMSE')
    ax1.set_xlabel('Number of waypoints $N$')
    ax1.set_ylabel('Deviation / mm')
    ax1.set_title('Path accuracy vs. $N$')
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    ax1.set_xticks(N_vals)

    # 右图: 开销
    ik_median = [ts[f"t_ik_total_median_ms"] for ts in timing_stats_list]
    total_median = [ts[f"t_total_median_ms"] for ts in timing_stats_list]

    ax2.plot(N_vals, ik_median, 'o-', color='#4daf4a', linewidth=2, markersize=8, label='IK total time')
    ax2.plot(N_vals, total_median, 's--', color='#984ea3', linewidth=2, markersize=8, label='Total planning time')
    ax2.set_xlabel('Number of waypoints $N$')
    ax2.set_ylabel('Time / ms')
    ax2.set_title('Planning cost vs. $N$ (median of 30 repeats)')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    ax2.set_xticks(N_vals)

    fig.suptitle('Accuracy–cost trade-off for different waypoint densities')

    for fmt, fp in [('svg', filepath_svg), ('png', filepath_png)]:
        fig.savefig(fp, format=fmt, dpi=300 if fmt == 'png' else None)
    plt.close(fig)

# =========================================================================
# 输出 CSV
# =========================================================================
def save_summary_csv(results_main, timing_stats_list, filepath):
    """保存汇总表."""
    rows = []
    for r, ts in zip(results_main, timing_stats_list):
        N = r["N"]
        rows.append({
            "N": N,
            "k_actual": r["k_actual"],
            "ik_converged": r["ik_converged_count"],
            "ik_total": N,
            "d_max_mm": round(r["d_max"] * 1000.0, 3),
            "d_rmse_mm": round(r["d_rmse"] * 1000.0, 3),
            "d_mean_mm": round(r["d_mean"] * 1000.0, 3),
            "d_p95_mm": round(r["d_p95"] * 1000.0, 3),
            "d_start_mm": round(r["d_start"] * 1000.0, 3),
            "d_end_mm": round(r["d_end"] * 1000.0, 3),
            "rot_max_deg": round(r["rot_max_deg"], 4),
            "rot_rmse_deg": round(r["rot_rmse_deg"], 4),
            "t_waypoint_gen_median_ms": round(ts["t_waypoint_gen_median_ms"], 4),
            "t_ik_total_median_ms": round(ts["t_ik_total_median_ms"], 4),
            "t_ik_per_point_median_ms": round(ts["t_ik_per_point_median_ms"], 4),
            "t_bspline_median_ms": round(ts["t_bspline_median_ms"], 4),
            "t_total_median_ms": round(ts["t_total_median_ms"], 4),
            "t_total_mean_ms": round(ts["t_total_mean_ms"], 4),
            "t_total_p95_ms": round(ts["t_total_p95_ms"], 4),
            "t_total_max_ms": round(ts["t_total_max_ms"], 4),
        })

    import csv
    with open(filepath, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(f"  [OK] {filepath}")

def save_trials_csv(all_trials, results_main, filepath):
    """保存每次计时重复的详细记录."""
    import csv
    with open(filepath, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow([
            "N", "repeat", "t_waypoint_gen_ms", "t_ik_total_ms",
            "t_ik_per_point_ms", "t_bspline_ms", "t_total_ms"
        ])
        for i, (trials, r) in enumerate(zip(all_trials, results_main)):
            N = r["N"]
            n_repeats = len(trials["t_waypoint_gen"])
            for rep in range(n_repeats):
                writer.writerow([
                    N, rep + 1,
                    round(trials["t_waypoint_gen"][rep] * 1000, 4),
                    round(trials["t_ik_total"][rep] * 1000, 4),
                    round(trials["t_ik_per_point"][rep] * 1000, 4),
                    round(trials["t_bspline"][rep] * 1000, 4),
                    round(trials["t_total"][rep] * 1000, 4),
                ])
    print(f"  [OK] {filepath}")

def save_paths_npz(results_main, filepath):
    """保存高密度采样路径数据."""
    data = {}
    for r in results_main:
        N = r["N"]
        data[f"N{N}_positions"] = r["positions_actual"]
        data[f"N{N}_deviations"] = r["deviations"]
        data[f"N{N}_u_hat"] = r["u_hat"]
        data[f"N{N}_rot_errors"] = r["rot_errors"]
        if "q_samples" in r:
            data[f"N{N}_q_samples"] = r["q_samples"]
    np.savez_compressed(filepath, **data)
    print(f"  [OK] {filepath}")

# =========================================================================
# 主实验
# =========================================================================
def main():
    print("=" * 70)
    print("  笛卡尔路径点密度实验")
    print("=" * 70)

    # --- 实验参数 ---
    q_start = np.array([0.0, -0.78, 0.0, -2.35, 0.0, 1.57, 0.78])
    q_end   = np.array([0.5, -0.2, 0.3, -1.5, 0.2, 1.0, 0.5])
    duration = 2.0

    T_start = forward_kinematics_flange(q_start)
    T_end = forward_kinematics_flange(q_end)

    print(f"\n起终 flange 位姿:")
    print(f"  T_start pos: {T_start[:3, 3]}")
    print(f"  T_end   pos: {T_end[:3, 3]}")
    print(f"  线段长度: {np.linalg.norm(T_end[:3, 3] - T_start[:3, 3])*1000:.1f} mm")

    ik_params = {
        "max_iter": 800,
        "tol_pos": 5e-4,
        "tol_rot": 5e-3,
        "damping": 0.08,
        "step_scale": 0.45,
    }

    N_main = [2, 3, 5, 9]
    N_fixed_k3 = [4, 5, 7, 9]
    N_TIMING_REPEATS = 31  # 1 预热 + 30 正式

    # =====================================================================
    # 主实验: N=2,3,5,9
    # =====================================================================
    print("\n" + "-" * 50)
    print("主实验: N ∈ {2, 3, 5, 9}")
    print("-" * 50)

    results_main = []
    timing_stats_main = []
    all_trials_main = []

    for N in N_main:
        print(f"\n>>> N={N} ...")
        result, tstats, trials = run_timing_repeats(
            N, T_start, T_end, q_start, duration, ik_params,
            n_repeats=N_TIMING_REPEATS
        )
        results_main.append(result)
        timing_stats_main.append(tstats)
        all_trials_main.append(trials)

        print(f"    k={result['k_actual']}, "
              f"IK: {result['ik_converged_count']}/{N} converged, "
              f"d_max={result['d_max']*1000:.2f} mm, "
              f"d_rmse={result['d_rmse']*1000:.2f} mm, "
              f"IK total median={tstats['t_ik_total_median_ms']:.2f} ms, "
              f"total median={tstats['t_total_median_ms']:.2f} ms")

    # =====================================================================
    # 固定三次样条辅助实验: N=4,5,7,9 (k=3)
    # =====================================================================
    print("\n" + "-" * 50)
    print("辅助实验: N ∈ {4, 5, 7, 9} (固定 k=3)")
    print("-" * 50)

    results_fixed_k3 = []
    for N in N_fixed_k3:
        print(f"\n>>> N={N} (k=3) ...")
        result = run_fixed_k3_trial(N, T_start, T_end, q_start, duration, ik_params)
        results_fixed_k3.append(result)
        print(f"    IK: {result['ik_converged_count']}/{N} converged, "
              f"d_max={result['d_max']*1000:.2f} mm, "
              f"d_rmse={result['d_rmse']*1000:.2f} mm")

    # =====================================================================
    # 输出 CSV
    # =====================================================================
    print("\n" + "=" * 50)
    print("保存数据文件...")
    print("=" * 50)

    save_summary_csv(results_main, timing_stats_main,
                     os.path.join(_DATA_DIR, "waypoint_density_summary.csv"))
    save_trials_csv(all_trials_main, results_main,
                    os.path.join(_DATA_DIR, "waypoint_density_trials.csv"))
    save_paths_npz(results_main,
                   os.path.join(_DATA_DIR, "waypoint_density_paths.npz"))

    # 辅助实验汇总表
    aux_rows = []
    for r in results_fixed_k3:
        aux_rows.append({
            "N": r["N"], "k_actual": r["k_actual"],
            "ik_converged": r["ik_converged_count"],
            "d_max_mm": round(r["d_max"] * 1000.0, 3),
            "d_rmse_mm": round(r["d_rmse"] * 1000.0, 3),
            "d_mean_mm": round(r["d_mean"] * 1000.0, 3),
            "d_p95_mm": round(r["d_p95"] * 1000.0, 3),
        })
    import csv
    with open(os.path.join(_DATA_DIR, "waypoint_density_fixed_k3.csv"), 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=aux_rows[0].keys())
        writer.writeheader()
        writer.writerows(aux_rows)

    # =====================================================================
    # 绘图
    # =====================================================================
    print("\n生成图片...")

    plot_3d_paths(
        results_main, T_start, T_end,
        os.path.join(_FIG_DIR, "waypoint_density_paths.svg"),
        os.path.join(_FIG_DIR, "waypoint_density_paths.png"),
    )
    print("  [OK] waypoint_density_paths.{svg,png}")

    plot_deviation_curves(
        results_main,
        os.path.join(_FIG_DIR, "waypoint_density_deviation.svg"),
        os.path.join(_FIG_DIR, "waypoint_density_deviation.png"),
    )
    print("  [OK] waypoint_density_deviation.{svg,png}")

    plot_tradeoff(
        results_main, timing_stats_main,
        os.path.join(_FIG_DIR, "waypoint_density_tradeoff.svg"),
        os.path.join(_FIG_DIR, "waypoint_density_tradeoff.png"),
    )
    print("  [OK] waypoint_density_tradeoff.{svg,png}")

    # =====================================================================
    # 打印最终汇总
    # =====================================================================
    print("\n" + "=" * 70)
    print("  最终汇总")
    print("=" * 70)
    print(f"\n{'N':>3s}  {'k':>2s}  {'IK OK':>6s}  {'d_max/mm':>10s}  {'d_rmse/mm':>10s}  {'IK med/ms':>10s}  {'Total med/ms':>12s}")
    print("-" * 70)
    for r, ts in zip(results_main, timing_stats_main):
        print(f"{r['N']:3d}  {r['k_actual']:2d}  {r['ik_converged_count']:3d}/{r['N']:<3d}  "
              f"{r['d_max']*1000:10.3f}  {r['d_rmse']*1000:10.3f}  "
              f"{ts['t_ik_total_median_ms']:10.3f}  {ts['t_total_median_ms']:12.3f}")

    print("\n=== 实验完成 ===")
    print(f"数据: {_DATA_DIR}/")
    print(f"图片: {_FIG_DIR}/")

if __name__ == "__main__":
    main()
