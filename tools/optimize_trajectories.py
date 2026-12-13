#!/usr/bin/env python3
"""
FIKA Autonomous Workcell - Automated Trajectory Optimization & Benchmarking Runner

Runs Iterations 0-7 over fika_recorded_waypoints.json, saves the validated
Conservative / Balanced / Fastest / Baseline profiles to fika_optimized_trajectories.json,
prints the comparison table, and generates comparison plots in optimization_results/.
"""

import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

FIKA_DIR = Path(__file__).resolve().parents[1]
if str(FIKA_DIR) not in sys.path:
    sys.path.insert(0, str(FIKA_DIR))

from fika_autonomous_core.optimizer import TrajectoryOptimizer  # noqa: E402


def generate_plots(results: dict, opt: TrajectoryOptimizer, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    iters = results["iterations"]
    profs = results["profiles"]
    base = profs["baseline"]
    bal = profs["balanced"]

    # 1. Cycle Time Breakdown & Iteration Progression
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))
    names = [c.name.replace("Iter ", "I") for c in iters]
    totals = [c.total_cycle_time_s for c in iters]
    colors = ["#7f8c8d"] + ["#2980b9"] * (len(iters) - 2) + ["#16a085"]
    bars = ax1.bar(range(len(names)), totals, color=colors)
    ax1.set_xticks(range(len(names)))
    ax1.set_xticklabels(names, rotation=28, ha="right", fontsize=8)
    ax1.set_ylabel("Cycle Time (s)")
    ax1.set_title("Cycle Time Across Optimization Iterations")
    ax1.grid(axis="y", alpha=0.3)
    for b, val in zip(bars, totals):
        ax1.text(b.get_x() + b.get_width() / 2, val + 0.3, f"{val:.1f}s", ha="center", fontsize=8)

    prof_labels = ["Baseline", "Conservative", "Balanced", "Fastest"]
    prof_objs = [profs["baseline"], profs["conservative"], profs["balanced"], profs["fastest"]]
    motion = [p.motion_time_s for p in prof_objs]
    pour = [p.pouring_time_s for p in prof_objs]
    grip = [p.gripper_time_s for p in prof_objs]
    settle = [p.settling_time_s for p in prof_objs]
    x = np.arange(len(prof_labels))
    ax2.bar(x, motion, label="Robot Motion", color="#3498db")
    ax2.bar(x, pour, bottom=motion, label="Pour Hold", color="#e67e22")
    b2 = np.array(motion) + np.array(pour)
    ax2.bar(x, grip, bottom=b2, label="Gripper", color="#9b59b6")
    b3 = b2 + np.array(grip)
    ax2.bar(x, settle, bottom=b3, label="Settling", color="#2ecc71")
    ax2.set_xticks(x)
    ax2.set_xticklabels(prof_labels)
    ax2.set_ylabel("Duration (s)")
    ax2.set_title("Cycle-Time Breakdown by Profile")
    ax2.legend(fontsize=8)
    ax2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_dir / "cycle_time_and_iterations.png", dpi=150)
    plt.close(fig)

    # 2. 3D Cartesian Paths: Baseline vs Balanced Optimized
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    for cand, style, lbl_prefix in [(base, "--", "Baseline"), (bal, "-", "Balanced")]:
        u10 = np.vstack([ep.cartesian_xyz for ep in cand.passes if ep.spec.robot == "ur10"])
        u10e = np.vstack([ep.cartesian_xyz for ep in cand.passes if ep.spec.robot == "ur10e"])
        ax.plot(u10[:, 0], u10[:, 1], u10[:, 2], style, color="#1f77b4", label=f"{lbl_prefix} UR10", linewidth=1.8)
        ax.plot(u10e[:, 0], u10e[:, 1], u10e[:, 2], style, color="#d62728", label=f"{lbl_prefix} UR10e", linewidth=1.8)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("3D Tool0 Cartesian Paths: Baseline vs Balanced Optimized")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out_dir / "cartesian_paths_3d.png", dpi=150)
    plt.close(fig)

    # 3. Joint Kinematics & Clearance vs Time (Baseline vs Balanced)
    fig, axes = plt.subplots(2, 2, figsize=(13, 8))
    for cand, clr, lbl in [(base, "#7f8c8d", "Baseline"), (bal, "#2980b9", "Balanced")]:
        t_all, v_norm, a_norm, clr_t, clr_vals = [], [], [], [], []
        t_off = 0.0
        for ep in cand.passes:
            t_seg = ep.times + t_off
            t_all.append(t_seg)
            v_norm.append(np.linalg.norm(ep.velocities, axis=1))
            a_norm.append(np.linalg.norm(ep.accelerations, axis=1))
            if not ep.spec.allow_table_object_contact:
                ts = np.linspace(t_seg[0], t_seg[-1], len(ep.clearance_trace_mm))
                clr_t.append(ts)
                clr_vals.append(np.array(ep.clearance_trace_mm))
            t_off = float(t_seg[-1])
        t_cat = np.concatenate(t_all)
        axes[0, 0].plot(t_cat, np.concatenate(v_norm), color=clr, label=lbl, linewidth=1.3)
        axes[0, 1].plot(t_cat, np.concatenate(a_norm), color=clr, label=lbl, linewidth=1.3)
        if clr_t:
            axes[1, 0].plot(np.concatenate(clr_t), np.concatenate(clr_vals), color=clr, label=lbl, linewidth=1.3)

    axes[0, 0].set_title("Joint Velocity Norm ||dq/dt|| vs Time")
    axes[0, 0].set_xlabel("Time (s)")
    axes[0, 0].set_ylabel("rad/s")
    axes[0, 0].legend(fontsize=8)
    axes[0, 0].grid(alpha=0.3)

    axes[0, 1].set_title("Joint Acceleration Norm ||d2q/dt2|| vs Time")
    axes[0, 1].set_xlabel("Time (s)")
    axes[0, 1].set_ylabel("rad/s^2")
    axes[0, 1].legend(fontsize=8)
    axes[0, 1].grid(alpha=0.3)

    axes[1, 0].axhline(20.0, color="r", linestyle="--", linewidth=1.0, label="20mm Min Limit")
    axes[1, 0].set_title("Minimum Collision Clearance vs Time")
    axes[1, 0].set_xlabel("Time (s)")
    axes[1, 0].set_ylabel("Clearance (mm)")
    axes[1, 0].legend(fontsize=8)
    axes[1, 0].grid(alpha=0.3)

    # 4. Pouring Spout-Tip TCP Invariance Check
    q_pour = opt.q("kettle_pouring_base_pose", "ur10e")
    p0, _ = opt.kin.fk_spout_tcp(q_pour)
    for dose_ml, clr in [(90.0, "#2ecc71"), (120.0, "#3498db"), (180.0, "#e74c3c")]:
        t_rad, t_deg = opt.pouring_engine.compute_pouring_angle_from_weight(500.0, dose_ml)
        fwd, _, _ = opt.pouring_engine.plan_spout_tcp_pour(q_pour, tilt_angle_rad=t_rad, target_volume_ml=dose_ml)
        drifts = [np.linalg.norm(opt.kin.fk_spout_tcp(q)[0] - p0) * 1000.0 for q in fwd]
        axes[1, 1].plot(np.linspace(0, t_deg, len(drifts)), drifts, color=clr, label=f"{dose_ml:.0f}ml ({t_deg:.1f} deg)")
    axes[1, 1].set_title("Kettle Spout Tip TCP Drift During Dynamic Pour")
    axes[1, 1].set_xlabel("Y-Axis Pour Tilt (deg)")
    axes[1, 1].set_ylabel("TCP Drift (mm)")
    axes[1, 1].legend(fontsize=8)
    axes[1, 1].grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_dir / "joint_kinematics_and_pouring.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="FIKA Multi-Iteration Trajectory Optimizer")
    parser.add_argument("--seed", type=int, default=42, help="Reproducible random seed")
    parser.add_argument("--dose-ml", type=float, default=120.0, help="Benchmark dose (ml)")
    parser.add_argument("--net-coffee-ml", type=float, default=500.0, help="Initial kettle coffee volume (ml)")
    args = parser.parse_args()

    opt = TrajectoryOptimizer(seed=args.seed)
    try:
        results = opt.run_all_iterations(dose_ml=args.dose_ml, net_coffee_ml=args.net_coffee_ml)
        saved_path = opt.save_profiles(results)
        out_dir = FIKA_DIR / "optimization_results"
        generate_plots(results, opt, out_dir)

        with open(out_dir / "waypoint_analysis.json", "w", encoding="utf-8") as f:
            json.dump(results["waypoints_analyzed"], f, indent=2)

        base = results["profiles"]["baseline"]
        print("\n" + "=" * 118)
        print("FIKA TRAJECTORY OPTIMIZATION — PERFORMANCE COMPARISON")
        print("=" * 118)
        print(f"{'Candidate':24s} | {'Cycle(s)':>8} | {'UR10(m)':>7} | {'UR10e(m)':>8} | {'Joint(rad)':>10} | {'Pass':>4} | {'Stops':>5} | {'MinClr(mm)':>10} | {'Obj J':>6} | {'Status'}")
        print("-" * 118)
        for c in results["iterations"] + [results["profiles"]["conservative"], results["profiles"]["balanced"], results["profiles"]["fastest"]]:
            jtot = c.ur10_joint_rad + c.ur10e_joint_rad
            tag = "PASS (sim-only)" if (c.feasible and c.sim_only) else ("PASS" if c.feasible else f"FAIL: {c.rejection_reason}")
            print(f"{c.name:24s} | {c.total_cycle_time_s:8.2f} | {c.ur10_cart_m:7.3f} | {c.ur10e_cart_m:8.3f} | {jtot:10.3f} | {c.motion_passes:4d} | {c.full_stops:5d} | {c.min_clearance_mm:10.1f} | {c.objective_j:6.4f} | {tag}")

        bal = results["profiles"]["balanced"]
        fast = results["profiles"]["fastest"]
        pct_t_bal = (1.0 - bal.total_cycle_time_s / base.total_cycle_time_s) * 100.0
        pct_t_fast = (1.0 - fast.total_cycle_time_s / base.total_cycle_time_s) * 100.0
        pct_c_bal = (1.0 - (bal.ur10_cart_m + bal.ur10e_cart_m) / (base.ur10_cart_m + base.ur10e_cart_m)) * 100.0
        pct_q_bal = (1.0 - (bal.ur10_joint_rad + bal.ur10e_joint_rad) / (base.ur10_joint_rad + base.ur10e_joint_rad)) * 100.0
        print("-" * 118)
        print(f"Balanced Reductions : Cycle Time -{pct_t_bal:.1f}% | Cartesian Travel -{pct_c_bal:.1f}% | Joint Travel -{pct_q_bal:.1f}% | Full Stops {base.full_stops} -> {bal.full_stops}")
        print(f"Fastest Reductions  : Cycle Time -{pct_t_fast:.1f}% ({base.total_cycle_time_s:.2f}s -> {fast.total_cycle_time_s:.2f}s)")
        print(f"Saved Profiles      : {saved_path}")
        print(f"Saved Plots         : {out_dir}")
    finally:
        opt.close()


if __name__ == "__main__":
    main()
