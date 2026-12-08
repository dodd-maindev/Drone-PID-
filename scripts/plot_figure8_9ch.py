#!/usr/bin/env python3
"""Generate 3x3 9-channel Figure-8 tracking & error plots (No Disturbance vs With Disturbance)."""

import csv
import shutil
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        cols: dict[str, list[float]] = {k: [] for k in reader.fieldnames or []}
        for row in reader:
            for k, v in row.items():
                cols[k].append(float(v))
    return {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}


def stats(arr: np.ndarray) -> tuple[float, float]:
    rmse = float(np.sqrt(np.mean(arr ** 2)))
    peak = float(np.max(np.abs(arr)))
    return rmse, peak


POS_SPECS = [
    (0, 0, "X (m)", "target_x", "actual_x"),
    (0, 1, "Y (m)", "target_y", "actual_y"),
    (0, 2, "Z (m)", "target_z", "actual_z"),
]

ERR_SPECS = [
    (1, 0, "E_x (m)", "err_x", "m"),
    (1, 1, "E_y (m)", "err_y", "m"),
    (1, 2, "E_z (m)", "err_z", "m"),
    (2, 0, "E_roll (deg)", "err_roll_deg", "°"),
    (2, 1, "E_pitch (deg)", "err_pitch_deg", "°"),
    (2, 2, "E_yaw (deg)", "err_yaw_deg", "°"),
]


def detect_cruise(data: dict[str, np.ndarray]) -> tuple[float, np.ndarray]:
    """Identify cruise start time and boolean mask after vertical takeoff finishes."""
    t = data["time_s"]
    nav = data["nav_mode"]
    x0, y0 = float(data["target_x"][0]), float(data["target_y"][0])
    dist_from_origin = np.hypot(data["target_x"] - x0, data["target_y"] - y0)
    moving_idx = np.where((nav == 5) & (t > 2.0) & (dist_from_origin > 0.15))[0]
    t_cruise_start = float(t[moving_idx[0]]) if len(moving_idx) > 0 else 6.0
    return t_cruise_start, (nav == 5) & (t >= t_cruise_start)


def apply_pub_rc() -> None:
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.5,
    })


def plot_one_case(
    data: dict[str, np.ndarray],
    title: str,
    subtitle: str,
    out_png: Path,
    primary_color: str,
    accent_color: str,
    summary_lines: list[str],
    case_key: str,
) -> None:
    t = data["time_s"]
    t_cruise_start, cruise_mask = detect_cruise(data)
    apply_pub_rc()

    fig, axes = plt.subplots(3, 3, figsize=(15.5, 10.5), sharex=True)
    fig.patch.set_facecolor("white")

    for r, c, label, tgt_k, act_k in POS_SPECS:
        ax = axes[r, c]
        ax.plot(t, data[tgt_k], ls="--", lw=1.45, color="#111827", label="Tham chiếu", zorder=2)
        ax.plot(t, data[act_k], ls="-", lw=1.65, color=primary_color, label="Thực tế", zorder=3)
        ax.axvline(t_cruise_start, color="#9ca3af", ls=":", lw=1.0, zorder=1)
        ax.set_title(label, pad=6)
        ax.set_ylabel(label)
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="upper right", frameon=True, framealpha=0.9, fontsize=8.5)

    summary_lines.append(f"=== {case_key}: {title} ===")
    summary_lines.append(
        f"Samples: {len(t)} | Duration: {t[-1]:.2f}s | Cruise start: {t_cruise_start:.2f}s | "
        f"Cruise min/max Z: {np.min(data['actual_z'][cruise_mask]):.2f}/{np.max(data['actual_z'][cruise_mask]):.2f}m"
    )

    for r, c, label, err_k, unit in ERR_SPECS:
        ax = axes[r, c]
        y = data[err_k]
        ax.axhline(0.0, color="#6b7280", ls="--", lw=0.95, zorder=1)
        ax.axvline(t_cruise_start, color="#9ca3af", ls=":", lw=1.0, zorder=1)
        ax.plot(t, y, color=accent_color, lw=1.35, zorder=3)
        ax.fill_between(t, 0.0, y, color=accent_color, alpha=0.10, zorder=2)

        y_cr = y[cruise_mask]
        cr_rmse, cr_max = stats(y_cr)
        full_rmse, full_max = stats(y)

        ymin, ymax = float(np.min(y)), float(np.max(y))
        span = max(ymax - ymin, 1e-3)
        ax.set_ylim(ymin - 0.10 * span, ymax + 0.30 * span)

        badge = f"Cruise RMSE: {cr_rmse:.3f} {unit}\nCruise Max:  {cr_max:.3f} {unit}"
        ax.text(
            0.98, 0.96, badge,
            transform=ax.transAxes, ha="right", va="top",
            fontsize=8.3, family="DejaVu Sans",
            bbox=dict(boxstyle="round,pad=0.3", facecolor="white", edgecolor="#cbd5e1", alpha=0.92),
        )
        ax.set_title(label, pad=6)
        ax.set_ylabel(label)
        ax.grid(True, linestyle="--", alpha=0.35)
        if r == 2:
            ax.set_xlabel("Thời gian t (s)")

        summary_lines.append(
            f"  {err_k:<15s}: Cruise RMSE={cr_rmse:7.4f} {unit}, Cruise Max={cr_max:7.4f} {unit} | "
            f"Full RMSE={full_rmse:7.4f} {unit}, Full Max={full_max:7.4f} {unit}"
        )

    summary_lines.append("")

    fig.suptitle(f"{title}\n{subtitle}", fontsize=13.5, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.945])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=300)
    plt.close(fig)


def plot_combined_case(
    data_clean: dict[str, np.ndarray],
    data_dist: dict[str, np.ndarray],
    title: str,
    subtitle: str,
    out_png: Path,
    clean_color: str,
    dist_color: str,
) -> None:
    """Overlay No-Disturbance vs With-Disturbance on 3x3 grid (3 curves on XYZ, 2 curves on errors)."""
    t_clean = data_clean["time_s"]
    t_cr_clean, mask_clean = detect_cruise(data_clean)
    t_cr_dist, mask_dist = detect_cruise(data_dist)
    t_dist = data_dist["time_s"] + (t_cr_clean - t_cr_dist)
    apply_pub_rc()

    fig, axes = plt.subplots(3, 3, figsize=(16.0, 10.8), sharex=True)
    fig.patch.set_facecolor("white")

    # Row 1: X, Y, Z -> 3 curves: Tham chiếu, Không nhiễu, Có nhiễu
    for r, c, label, tgt_k, act_k in POS_SPECS:
        ax = axes[r, c]
        ax.plot(t_dist, data_dist[act_k], ls="-", lw=1.35, color=dist_color, alpha=0.88, label="Có nhiễu", zorder=2)
        ax.plot(t_clean, data_clean[act_k], ls="-", lw=1.55, color=clean_color, label="Không nhiễu", zorder=3)
        ax.plot(t_clean, data_clean[tgt_k], ls="--", lw=1.45, color="#111827", label="Tham chiếu", zorder=4)
        ax.axvline(t_cr_clean, color="#9ca3af", ls=":", lw=1.0, zorder=1)
        ax.set_title(label, pad=6)
        ax.set_ylabel(label)
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="upper right", frameon=True, framealpha=0.92, fontsize=8.3)

    # Row 2 & 3: Errors -> 2 curves: Không nhiễu vs Có nhiễu
    for r, c, label, err_k, unit in ERR_SPECS:
        ax = axes[r, c]
        y_clean = data_clean[err_k]
        y_dist = data_dist[err_k]
        rmse_clean, _ = stats(y_clean[mask_clean])
        rmse_dist, _ = stats(y_dist[mask_dist])

        ax.axhline(0.0, color="#6b7280", ls="--", lw=0.9, zorder=1)
        ax.axvline(t_cr_clean, color="#9ca3af", ls=":", lw=1.0, zorder=1)
        ax.plot(
            t_dist, y_dist, lw=1.20, color=dist_color, alpha=0.84,
            label=f"Có nhiễu (RMSE: {rmse_dist:.3f} {unit})", zorder=2,
        )
        ax.plot(
            t_clean, y_clean, lw=1.45, color=clean_color, alpha=0.96,
            label=f"Không nhiễu (RMSE: {rmse_clean:.3f} {unit})", zorder=3,
        )

        ymin = float(min(np.min(y_clean), np.min(y_dist)))
        ymax = float(max(np.max(y_clean), np.max(y_dist)))
        span = max(ymax - ymin, 1e-3)
        ax.set_ylim(ymin - 0.10 * span, ymax + 0.34 * span)

        ax.set_title(label, pad=6)
        ax.set_ylabel(label)
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="upper right", frameon=True, framealpha=0.92, fontsize=8.2)
        if r == 2:
            ax.set_xlabel("Thời gian t (s)")

    fig.suptitle(f"{title}\n{subtitle}", fontsize=13.5, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.945])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=300)
    plt.close(fig)


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    data_dir = root / "logs" / "figure8_disturbance"
    mirror_dir = root / "DroneHITL" / "logs" / "figure8_disturbance"

    cases = [
        (
            "IFTSMC_NO_DISTURB",
            data_dir / "data_iftsmc_no_disturb.csv",
            data_dir / "iftsmc_fig1_khong_nhieu.png",
            "Bộ điều khiển IFTSMC — Fig. 1: Không nhiễu",
            "Quỹ đạo số 8 trong Gazebo 6-DOF (SIL PC @ 200 Hz, không gió & không nhiễu loạn)",
            "#1d4ed8",
            "#2563eb",
        ),
        (
            "IFTSMC_WITH_DISTURB",
            data_dir / "data_iftsmc_with_disturb.csv",
            data_dir / "iftsmc_fig2_co_nhieu.png",
            "Bộ điều khiển IFTSMC — Fig. 2: Có nhiễu",
            "Quỹ đạo số 8 trong Gazebo 6-DOF (Gió động 3.0/-2.0 m/s + nhiễu mô-men xoắn & EKF)",
            "#1e40af",
            "#dc2626",
        ),
        (
            "RL_NO_DISTURB",
            data_dir / "data_rl_no_disturb.csv",
            data_dir / "rl_fig1_khong_nhieu.png",
            "Bộ điều khiển RL Critic-Only + ESO — Fig. 1: Không nhiễu",
            "Quỹ đạo số 8 trong Gazebo 6-DOF (SIL PC @ 200 Hz, không gió & không nhiễu loạn)",
            "#047857",
            "#059669",
        ),
        (
            "RL_WITH_DISTURB",
            data_dir / "data_rl_with_disturb.csv",
            data_dir / "rl_fig2_co_nhieu.png",
            "Bộ điều khiển RL Critic-Only + ESO — Fig. 2: Có nhiễu",
            "Quỹ đạo số 8 trong Gazebo 6-DOF (Gió động 3.0/-2.0 m/s + nhiễu mô-men xoắn & EKF)",
            "#065f46",
            "#d97706",
        ),
    ]

    summary_lines: list[str] = []
    loaded: dict[str, dict[str, np.ndarray]] = {}
    for key, csv_path, png_path, title, subtitle, pcol, acol in cases:
        data = load_csv(csv_path)
        loaded[key] = data
        plot_one_case(data, title, subtitle, png_path, pcol, acol, summary_lines, key)
        print(f"Saved: {png_path}")

    combined_specs = [
        (
            "IFTSMC_NO_DISTURB",
            "IFTSMC_WITH_DISTURB",
            data_dir / "iftsmc_combined_khong_vs_co_nhieu.png",
            "Bộ điều khiển IFTSMC — So sánh Không nhiễu vs Có nhiễu",
            "Quỹ đạo số 8 Gazebo 6-DOF (SIL PC @ 200 Hz): Tham chiếu vs Không nhiễu vs Có nhiễu",
            "#2563eb",
            "#dc2626",
        ),
        (
            "RL_NO_DISTURB",
            "RL_WITH_DISTURB",
            data_dir / "rl_combined_khong_vs_co_nhieu.png",
            "Bộ điều khiển RL Critic-Only + ESO — So sánh Không nhiễu vs Có nhiễu",
            "Quỹ đạo số 8 Gazebo 6-DOF (SIL PC @ 200 Hz): Tham chiếu vs Không nhiễu vs Có nhiễu",
            "#059669",
            "#ea580c",
        ),
    ]
    for clean_k, dist_k, out_png, title, subtitle, ccol, dcol in combined_specs:
        plot_combined_case(loaded[clean_k], loaded[dist_k], title, subtitle, out_png, ccol, dcol)
        print(f"Saved: {out_png}")

    summary_path = data_dir / "metrics_summary.txt"
    summary_path.write_text("\n".join(summary_lines), encoding="utf-8")
    print(f"Saved: {summary_path}")

    mirror_dir.mkdir(parents=True, exist_ok=True)
    for item in data_dir.iterdir():
        if item.is_file():
            shutil.copy2(item, mirror_dir / item.name)
    print(f"Synced outputs to: {mirror_dir}")


if __name__ == "__main__":
    main()
