#!/usr/bin/env python3
"""
scripts/plot_figure8_comparison.py
===============================================================================
Save verified Figure-8 flight CSV datasets and generate separate, clean
300-DPI Python (Matplotlib) charts — strictly 1 algorithm per figure — for:
  - IFTSMC (Integral Fast Terminal Sliding Mode Control)
  - RL Critic-Only + ESO
"""

import argparse
import csv
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401


RADIUS_M = 7.5


def load_flight_csv(csv_path: Path):
    rows = []
    with csv_path.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({
                "time_s": float(r["time_s"]),
                "target_x": float(r["target_x"]),
                "target_y": float(r["target_y"]),
                "target_z": float(r["target_z"]),
                "actual_x": float(r["actual_x"]),
                "actual_y": float(r["actual_y"]),
                "actual_z": float(r["actual_z"]),
                "err_x": float(r["err_x"]),
                "err_y": float(r["err_y"]),
                "err_z": float(r["err_z"]),
                "err_dist_3d": float(r["err_dist_3d"]),
                "wp_seq": int(r["wp_seq"]),
                "nav_mode": int(r["nav_mode"]),
            })
    return rows


def to_arrays(rows):
    return {k: np.array([r[k] for r in rows]) for k in rows[0].keys()}


def compute_metrics(arr):
    mask = (arr["nav_mode"] == 5) & (arr["wp_seq"] >= 1)
    cruise_idx = np.where(mask)[0]
    t_cruise_start = float(arr["time_s"][cruise_idx[0]]) if len(cruise_idx) else 0.0

    ex = arr["err_x"][mask]
    ey = arr["err_y"][mask]
    ez = arr["err_z"][mask]
    e3 = arr["err_dist_3d"][mask]
    exy = np.hypot(ex, ey)

    tx = arr["target_x"][mask]
    ty = arr["target_y"][mask]
    ax = arr["actual_x"][mask]
    ay = arr["actual_y"][mask]
    cx_mid = 0.5 * (float(np.min(tx)) + float(np.max(tx)))
    cy_mid = 0.5 * (float(np.min(ty)) + float(np.max(ty)))

    centers_x = np.where(tx >= cx_mid, cx_mid + RADIUS_M, cx_mid - RADIUS_M)
    rad_err = np.abs(np.hypot(ax - centers_x, ay - cy_mid) - RADIUS_M)

    def rmse(v):
        return float(np.sqrt(np.mean(v * v)))

    return {
        "n_total": int(len(arr["time_s"])),
        "n_cruise": int(np.sum(mask)),
        "t_end": float(arr["time_s"][-1]),
        "t_cruise_start": t_cruise_start,
        "mask": mask,
        "cx_mid": cx_mid,
        "cy_mid": cy_mid,
        "rad_err": rad_err,
        "rmse_x": rmse(ex),
        "rmse_y": rmse(ey),
        "rmse_z": rmse(ez),
        "rmse_xy": rmse(exy),
        "rmse_3d": rmse(e3),
        "mean_3d": float(np.mean(e3)),
        "max_3d": float(np.max(e3)),
        "rad_rmse": rmse(rad_err),
        "rad_mean": float(np.mean(rad_err)),
        "rad_max": float(np.max(rad_err)),
    }


def setup_style():
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "axes.titlesize": 12,
        "axes.titleweight": "bold",
        "axes.labelsize": 10.5,
        "axes.grid": True,
        "grid.linestyle": "--",
        "grid.alpha": 0.35,
        "axes.facecolor": "white",
        "figure.facecolor": "white",
        "legend.frameon": True,
        "legend.framealpha": 0.94,
        "legend.edgecolor": "#CBD5E1",
    })


def plot_single_2d_xy(arr, m, algo_label, color_hex, tint_bg, tint_edge, out_path: Path):
    fig, ax = plt.subplots(figsize=(6.2, 7.6), dpi=300)
    mk = m["mask"]
    cx_mid, cy_mid = m["cx_mid"], m["cy_mid"]

    th = np.linspace(0, 2 * np.pi, 361)
    top_x = cx_mid + RADIUS_M * (1.0 - np.cos(th))
    top_y = cy_mid + RADIUS_M * np.sin(th)
    bot_x = cx_mid - RADIUS_M * (1.0 - np.cos(th))
    bot_y = cy_mid + RADIUS_M * np.sin(th)
    ref_x = np.concatenate([top_x, bot_x])
    ref_y = np.concatenate([top_y, bot_y])

    ax.plot(ref_y, ref_x, linestyle="--", linewidth=1.7, color="#1E293B", label="Reference (R = 7.5 m)", zorder=3)
    ax.plot(arr["actual_y"][mk], arr["actual_x"][mk], linewidth=1.9, color=color_hex,
            label=f"{algo_label} Actual", zorder=4)
    ax.plot(cy_mid, cx_mid, marker="*", markersize=10, color="#DC2626", zorder=6, label="Home (0, 0)")
    ax.plot([cy_mid, cy_mid], [cx_mid + RADIUS_M, cx_mid - RADIUS_M],
            linestyle="none", marker="+", markersize=8, color="#64748B", alpha=0.85)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(-10.5, 10.5)
    ax.set_ylim(-17.5, 22.8)
    ax.set_yticks([-15, -10, -5, 0, 5, 10, 15])
    ax.set_xlabel("Y (m)")
    ax.set_ylabel("X North (m)")
    ax.set_title(f"{algo_label} — 2D Figure-8 Trajectory (2 Laps)", pad=10)

    ax.text(0.50, 0.97,
            f"Cruise RMSE 3D: {m['rmse_3d']:.3f} m  |  XY: {m['rmse_xy']:.3f} m\n"
            f"Circle Radial RMSE: {m['rad_rmse']:.3f} m  |  Max 3D: {m['max_3d']:.3f} m",
            transform=ax.transAxes, va="top", ha="center", fontsize=8.8,
            bbox=dict(boxstyle="round,pad=0.38", facecolor=tint_bg, edgecolor=tint_edge))

    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.09), fontsize=9, ncol=3)
    fig.tight_layout()
    fig.savefig(out_path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def plot_single_3d(arr, m, algo_label, color_hex, out_path: Path):
    fig = plt.figure(figsize=(10.2, 7.2), dpi=300)
    ax = fig.add_subplot(111, projection="3d")
    mk = m["mask"]

    ax.plot(arr["target_y"], arr["target_x"], arr["target_z"],
            linestyle="--", linewidth=1.6, color="#1E293B", label="Reference Trajectory (Z = 5.0 m)")
    ax.plot(arr["actual_y"], arr["actual_x"], arr["actual_z"],
            linewidth=1.8, color=color_hex,
            label=f"{algo_label} Actual (RMSE 3D = {m['rmse_3d']:.3f} m)")
    ax.plot(arr["actual_y"][mk], arr["actual_x"][mk], np.zeros(np.sum(mk)),
            linewidth=1.0, color=color_hex, alpha=0.30, label="Ground Projection (Z = 0)")
    ax.scatter([0.0], [0.0], [0.12], color="#DC2626", s=65, marker="^", label="Takeoff Home (0,0,0)")

    ax.set_xlabel("Y (m)", labelpad=8)
    ax.set_ylabel("X North (m)", labelpad=10)
    ax.set_zlabel("Altitude Z (m)", labelpad=8)
    ax.set_xlim(-10.0, 10.0)
    ax.set_ylim(-17.0, 17.0)
    ax.set_zlim(0.0, 6.5)
    ax.set_box_aspect((1.0, 1.7, 0.55))
    ax.view_init(elev=27, azim=-46)
    ax.set_title(f"{algo_label} — 3D Figure-8 Flight Path (Gazebo 6-DOF)", pad=12)
    ax.legend(loc="upper left", fontsize=9)
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_single_time_series(arr, m, algo_label, color_hex, out_path: Path):
    fig, axes = plt.subplots(4, 1, figsize=(11.8, 9.4), sharex=True, dpi=300)
    t = arr["time_s"]
    c_ref = "#1E293B"

    specs = [
        ("target_x", "actual_x", "X North (m)"),
        ("target_y", "actual_y", "Y (m)"),
        ("target_z", "actual_z", "Altitude Z (m)"),
    ]
    for idx, (tk, ak, ylabel) in enumerate(specs):
        ax = axes[idx]
        ax.plot(t, arr[tk], linestyle="--", linewidth=1.6, color=c_ref, label="Reference")
        ax.plot(t, arr[ak], linewidth=1.6, color=color_hex, label=algo_label)
        ax.axvline(m["t_cruise_start"], color="#64748B", linestyle=":", linewidth=1.2,
                   label="Figure-8 Cruise Start" if idx == 0 else None)
        ax.set_ylabel(ylabel)
        if idx == 0:
            ax.set_ylim(-16.5, 20.5)
            ax.legend(loc="upper right", ncol=3, fontsize=9)

    ax3 = axes[3]
    ax3.plot(t, arr["err_dist_3d"], linewidth=1.55, color=color_hex,
             label=f"{algo_label} 3D Error (Cruise RMSE = {m['rmse_3d']:.3f} m, Max = {m['max_3d']:.3f} m)")
    ax3.axhline(m["rmse_3d"], color=color_hex, linestyle="--", linewidth=1.0, alpha=0.65)
    ax3.axvline(m["t_cruise_start"], color="#64748B", linestyle=":", linewidth=1.2)
    ax3.set_ylabel("3D Error ||e|| (m)")
    ax3.set_xlabel("Flight Time t (s)")
    ax3.set_ylim(bottom=0.0)
    ax3.legend(loc="upper right", fontsize=9)

    axes[0].set_title(f"{algo_label} — Time-Domain Figure-8 Tracking: X(t), Y(t), Z(t) and ||e(t)||")
    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_single_error_summary(arr, m, algo_label, color_hex, out_path: Path):
    fig, (ax0, ax1) = plt.subplots(1, 2, figsize=(12.8, 5.2), gridspec_kw={"width_ratios": [1.15, 1.0]}, dpi=300)

    t_c = arr["time_s"][m["mask"]] - m["t_cruise_start"]
    ax0.plot(t_c, m["rad_err"], linewidth=1.5, color=color_hex,
             label=f"Radial Error (RMSE = {m['rad_rmse']:.3f} m)")
    ax0.axhline(m["rad_rmse"], color=color_hex, linestyle="--", linewidth=1.1, alpha=0.75,
                label=f"RMSE Line ({m['rad_rmse']:.3f} m)")
    ax0.set_title("(a) Circle Roundness Error |r(t) - 7.5 m|")
    ax0.set_xlabel("Cruise Time Since Entering Circle (s)")
    ax0.set_ylabel("Radial Deviation |r - R| (m)")
    ax0.set_ylim(0.0, max(0.75, float(np.max(m["rad_err"])) * 1.18))
    ax0.legend(loc="upper right", fontsize=9)

    labels = ["RMSE X", "RMSE Y", "RMSE Z", "RMSE XY", "RMSE 3D", "Radial\nRMSE"]
    vals = [m["rmse_x"], m["rmse_y"], m["rmse_z"], m["rmse_xy"], m["rmse_3d"], m["rad_rmse"]]
    bars = ax1.bar(np.arange(len(labels)), vals, width=0.52, color=color_hex, alpha=0.90)
    for rect in bars:
        h = rect.get_height()
        ax1.text(rect.get_x() + rect.get_width() / 2, h + 0.012, f"{h:.3f} m",
                 ha="center", va="bottom", fontsize=8.5, fontweight="bold", color=color_hex)

    ax1.set_xticks(np.arange(len(labels)))
    ax1.set_xticklabels(labels, fontsize=9)
    ax1.set_ylabel("Tracking Error (m)")
    ax1.set_ylim(0.0, max(vals) * 1.22)
    ax1.set_title("(b) Cruise RMSE Summary")

    fig.suptitle(f"{algo_label} — Figure-8 Quantitative Error Analysis (2 Laps, EKF)", fontsize=12.5, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def main():
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="Save & Plot Figure-8 Tracking Results Individually (1 Algo/Chart)")
    parser.add_argument("--iftsmc", type=Path, default=repo_root / "logs/iftsmc/figure8/latest_trajectory.csv")
    parser.add_argument("--rl", type=Path, default=repo_root / "logs/critic/figure8/latest_trajectory.csv")
    parser.add_argument("--out", type=Path, default=repo_root / "logs/figure8_benchmark")
    args = parser.parse_args()

    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)

    saved_if = out_dir / "data_iftsmc_figure8.csv"
    saved_rl = out_dir / "data_rl_critic_figure8.csv"
    shutil.copy2(args.iftsmc, saved_if)
    shutil.copy2(args.rl, saved_rl)

    d_if = to_arrays(load_flight_csv(saved_if))
    d_rl = to_arrays(load_flight_csv(saved_rl))
    m_if = compute_metrics(d_if)
    m_rl = compute_metrics(d_rl)

    summary_lines = [
        "=== FIGURE-8 FLIGHT BENCHMARK SUMMARY (Gazebo Harmonic 6-DOF, EKF) ===",
        f"IFTSMC CSV : {saved_if}",
        f"RL CSV     : {saved_rl}",
        "",
        f"IFTSMC     : total={m_if['n_total']} ({m_if['t_end']:.2f}s), cruise={m_if['n_cruise']} samples",
        f"             RMSE X={m_if['rmse_x']:.4f} m, Y={m_if['rmse_y']:.4f} m, Z={m_if['rmse_z']:.4f} m, "
        f"XY={m_if['rmse_xy']:.4f} m, 3D={m_if['rmse_3d']:.4f} m, Mean3D={m_if['mean_3d']:.4f} m, Max3D={m_if['max_3d']:.4f} m",
        f"             Circle Radial (R=7.5m): RMSE={m_if['rad_rmse']:.4f} m, Mean={m_if['rad_mean']:.4f} m, Max={m_if['rad_max']:.4f} m",
        "",
        f"RL+ESO     : total={m_rl['n_total']} ({m_rl['t_end']:.2f}s), cruise={m_rl['n_cruise']} samples",
        f"             RMSE X={m_rl['rmse_x']:.4f} m, Y={m_rl['rmse_y']:.4f} m, Z={m_rl['rmse_z']:.4f} m, "
        f"XY={m_rl['rmse_xy']:.4f} m, 3D={m_rl['rmse_3d']:.4f} m, Mean3D={m_rl['mean_3d']:.4f} m, Max3D={m_rl['max_3d']:.4f} m",
        f"             Circle Radial (R=7.5m): RMSE={m_rl['rad_rmse']:.4f} m, Mean={m_rl['rad_mean']:.4f} m, Max={m_rl['rad_max']:.4f} m",
    ]
    summary_txt = "\n".join(summary_lines) + "\n"
    (out_dir / "metrics_summary.txt").write_text(summary_txt, encoding="utf-8")
    print(summary_txt)

    setup_style()

    for prefix, arr, m, label, color, bg, edge in [
        ("iftsmc", d_if, m_if, "IFTSMC (EKF)", "#1D4ED8", "#EFF6FF", "#93C5FD"),
        ("rl",     d_rl, m_rl, "RL Critic-Only + ESO (EKF)", "#0F766E", "#F0FDFA", "#5EEAD4"),
    ]:
        plot_single_2d_xy(arr, m, label, color, bg, edge, out_dir / f"{prefix}_1_2d_xy.png")
        plot_single_3d(arr, m, label, color, out_dir / f"{prefix}_2_3d.png")
        plot_single_time_series(arr, m, label, color, out_dir / f"{prefix}_3_time_series.png")
        plot_single_error_summary(arr, m, label, color, out_dir / f"{prefix}_4_error_summary.png")

    print(f"Saved 8 individual PNG plots (4 IFTSMC + 4 RL Critic+ESO) into: {out_dir}")


if __name__ == "__main__":
    main()
