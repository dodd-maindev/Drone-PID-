#!/usr/bin/env python3
"""Generate Hình 2.5 (We convergence) and MATLAB-style 3D Figure-8 comparison plots."""

import shutil
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

from plot_rl_weights import load_weights_csv, plot_single_group
from plot_figure8_9ch import load_csv


def plot_3d_comparison(
    data_rl: dict[str, np.ndarray],
    data_iftsmc: dict[str, np.ndarray],
    title: str,
    out_png: Path,
) -> None:
    """Plot MATLAB-style 3D trajectory comparison: Reference vs Critic-Only vs IFTSMC."""
    del title  # Keep canvas clean like MATLAB figure ready for Word caption
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "mathtext.fontset": "cm",
        "font.size": 10.5,
        "axes.titlesize": 12.0,
        "axes.titleweight": "bold",
        "axes.labelsize": 11.0,
        "axes.labelsize": 13.5,
    })

    fig = plt.figure(figsize=(10.2, 6.8), dpi=300)
    fig.patch.set_facecolor("white")
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#f8fafc")
    fig = plt.figure(figsize=(11.2, 5.9), dpi=300, facecolor="#f2f2f2")
    ax = fig.add_axes([0.02, 0.04, 0.96, 0.92], projection="3d")
    ax.set_facecolor("#f2f2f2")
    ax.set_proj_type("ortho")

    # White 3D panes & subtle grid matching MATLAB 3D figure look
    # Pure white 3D walls & crisp subtle grid matching MATLAB publication style
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.pane.fill = True
        axis.pane.set_facecolor((1.0, 1.0, 1.0, 0.96))
        axis.pane.set_edgecolor("#cbd5e1")
        axis._axinfo["grid"]["color"] = (0.80, 0.84, 0.88, 0.55)
        axis._axinfo["grid"]["linewidth"] = 0.6
        axis.pane.set_facecolor((1.0, 1.0, 1.0, 1.0))
        axis.pane.set_edgecolor("#d9d9d9")
        axis._axinfo["grid"]["color"] = (0.85, 0.85, 0.85, 0.75)
        axis._axinfo["grid"]["linewidth"] = 0.55
        axis.line.set_color("#666666")
        axis.line.set_linewidth(0.8)

    # Ground-plane shadow at z=0 so Figure-8 depth and 5m altitude read immediately
    ax.plot(data_rl["target_x"], data_rl["target_y"], np.zeros_like(data_rl["target_z"]),
            color="#94a3b8", ls=":", lw=0.9, alpha=0.35, zorder=1)
    ax.tick_params(colors="#333333", labelsize=10.5, pad=3)

    # Exact 3 comparison curves matching reference screenshot
    # Exact 3 comparison curves matching MATLAB screenshot (no floor shadow)
    ax.plot(data_rl["target_x"], data_rl["target_y"], data_rl["target_z"],
            color="#111827", ls="-", lw=1.35, label="Quỹ đạo đặt", zorder=2)
            color="#111111", ls="-", lw=1.15, label="Quỹ đạo đặt", zorder=2)
    ax.plot(data_rl["actual_x"], data_rl["actual_y"], data_rl["actual_z"],
            color="#e60000", ls="-.", lw=2.10, label="Critic-Only", zorder=4)
    ax.plot(data_iftsmc["actual_x"], data_iftsmc["actual_y"], data_iftsmc["actual_z"],
            color="#1d4ed8", ls="--", lw=1.55, label="IFTSMC", zorder=3)
    ax.plot(data_rl["actual_x"], data_rl["actual_y"], data_rl["actual_z"],
            color="#dc2626", ls="-.", lw=1.95, label="Critic-Only", zorder=4)
            color="#0033ff", ls="--", lw=1.45, label="IFTSMC", zorder=3)

    ax.set_xlim(-17.0, 17.0)
    ax.set_ylim(-9.5, 9.5)
    ax.set_zlim(0.0, 6.2)
    ax.set_box_aspect((1.55, 1.05, 0.72))
    ax.view_init(elev=28, azim=-48)
    ax.set_xlim(-16.0, 16.0)
    ax.set_ylim(-8.5, 8.5)
    ax.set_zlim(0.0, 6.0)
    ax.set_xticks([-15, -10, -5, 0, 5, 10, 15])
    ax.set_yticks([-8, -4, 0, 4, 8])
    ax.set_zticks([0, 1, 2, 3, 4, 5, 6])

    ax.set_xlabel("x [m]", labelpad=10)
    ax.set_ylabel("y [m]", labelpad=10)
    ax.set_zlabel("z [m]", labelpad=8)
    ax.set_title(title, pad=12)
    ax.set_box_aspect((1.70, 1.25, 0.82), zoom=1.18)
    ax.view_init(elev=18, azim=-126)

    ax.legend(
    ax.set_xlabel(r"$x\ [m]$", fontsize=13.5, labelpad=10, color="#222222")
    ax.set_ylabel(r"$y\ [m]$", fontsize=13.5, labelpad=10, color="#222222")
    ax.set_zlabel(r"$z\ [m]$", fontsize=13.5, labelpad=8, color="#222222")

    leg = ax.legend(
        loc="upper center",
        bbox_to_anchor=(0.50, 0.96),
        bbox_to_anchor=(0.50, 0.90),
        ncol=3,
        frameon=True,
        framealpha=0.95,
        fancybox=False,
        framealpha=1.0,
        facecolor="white",
        edgecolor="#94a3b8",
        fontsize=10.0,
        edgecolor="#666666",
        fontsize=10.5,
        handlelength=2.4,
        columnspacing=1.1,
        handletextpad=0.45,
    )
    leg.get_frame().set_linewidth(0.75)

    fig.subplots_adjust(left=0.03, right=0.88, bottom=0.06, top=0.90)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=300, bbox_inches="tight", pad_inches=0.25)
    fig.savefig(out_png, dpi=300, facecolor="#f2f2f2")
    plt.close(fig)


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    data_dir = root / "logs" / "figure8_disturbance"
    mirror_dir = root / "DroneHITL" / "logs" / "figure8_disturbance"

    # 1. Hình 2.5 (We convergence, No Disturbance)
    w_data = load_weights_csv(data_dir / "data_rl_weights_no_disturb.csv")
    plot_single_group(
        w_data["time_s"], w_data, "we", "e",
        "Hình 2.5. Hội tụ trọng số mạng nơ-ron mạch vòng điều khiển tư thế ($W_e$) — Không nhiễu",
        "Thời gian [s]",
        data_dir / "hinh25_we_khong_nhieu.png",
    )
    print(f"Saved: {data_dir / 'hinh25_we_khong_nhieu.png'}")

    # 2. 3D Trajectory comparisons (No Disturbance & With Disturbance)
    rl_clean = load_csv(data_dir / "data_rl_no_disturb.csv")
    if_clean = load_csv(data_dir / "data_iftsmc_no_disturb.csv")
    plot_3d_comparison(
        rl_clean, if_clean,
        "So sánh quỹ đạo bay 3D giữa Critic-Only và IFTSMC — Không nhiễu",
        data_dir / "hinh26_3d_khong_nhieu.png",
    )
    print(f"Saved: {data_dir / 'hinh26_3d_khong_nhieu.png'}")

    rl_dist = load_csv(data_dir / "data_rl_with_disturb.csv")
    if_dist = load_csv(data_dir / "data_iftsmc_with_disturb.csv")
    plot_3d_comparison(
        rl_dist, if_dist,
        "So sánh quỹ đạo bay 3D giữa Critic-Only và IFTSMC — Có nhiễu",
        data_dir / "hinh26_3d_co_nhieu.png",
    )
    print(f"Saved: {data_dir / 'hinh26_3d_co_nhieu.png'}")

    mirror_dir.mkdir(parents=True, exist_ok=True)
    for item in data_dir.iterdir():
        if item.is_file():
            shutil.copy2(item, mirror_dir / item.name)
    print(f"Synced outputs to: {mirror_dir}")


if __name__ == "__main__":
    main()
