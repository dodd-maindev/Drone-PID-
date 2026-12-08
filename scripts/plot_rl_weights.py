#!/usr/bin/env python3
"""Plot online Critic-Only neural network weight convergence (Wp, We) from Gazebo flight."""

import csv
import shutil
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


MATLAB_COLORS = [
    "#0072BD",  # blue
    "#D95319",  # orange-red
    "#EDB120",  # amber
    "#7E2F8E",  # purple
    "#77AC30",  # green
    "#4DBEEE",  # cyan
    "#A2142F",  # maroon
    "#0F766E",  # teal
    "#475569",  # slate
]


def load_weights_csv(path: Path) -> dict[str, np.ndarray]:
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        cols: dict[str, list[float]] = {k: [] for k in reader.fieldnames or []}
        for row in reader:
            for k, v in row.items():
                cols[k].append(float(v))
    return {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}


def plot_single_group(
    t: np.ndarray,
    data: dict[str, np.ndarray],
    prefix: str,
    axis_letter: str,
    title: str,
    xlabel: str,
    out_png: Path,
) -> list[str]:
    symbol_tex = f"W_{axis_letter}"
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10.5,
        "axes.titlesize": 11.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 11,
    })

    fig, ax = plt.subplots(figsize=(9.6, 5.2), dpi=300)
    fig.patch.set_facecolor("white")

    lines = [f"=== {prefix.upper()} ({symbol_tex}) — Normalized W(t)/W(0) ==="]
    all_norm = []
    for i in range(9):
        col = f"{prefix}{i}"
        raw = data[col]
        w0 = raw[0]
        norm = raw / w0 if abs(w0) > 1e-12 else raw
        all_norm.append(norm)
        pct = 100.0 * (raw[-1] - w0) / abs(w0) if abs(w0) > 1e-12 else 0.0
        lines.append(
            f"  {col}: init={w0:.6f} -> final={raw[-1]:.6f} "
            f"(min={np.min(raw):.6f}, max={np.max(raw):.6f}, norm_final={norm[-1]:.6f}, delta={pct:+.4f}%)"
        )
        lbl = rf"$W_{{{axis_letter},{i+1}}}$ ({norm[-1]:.4f})"
        ax.plot(t, norm, lw=1.7, color=MATLAB_COLORS[i], label=lbl)

    stacked = np.vstack(all_norm)
    ymin, ymax = float(np.min(stacked)), float(np.max(stacked))
    span = max(ymax - ymin, 1e-5)
    ax.set_ylim(ymin - 0.12 * span, ymax + 0.12 * span)
    ax.set_xlim(0.0, float(t[-1]))

    ax.axhline(1.0, color="#94a3b8", ls=":", lw=0.9, zorder=1)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(rf"${symbol_tex}(t) / {symbol_tex}(0)$")
    ax.set_title(title, pad=10)
    ax.tick_params(direction="in", top=True, right=True)
    ax.grid(True, linestyle="-", color="#cbd5e1", alpha=0.45)

    ax.legend(
        bbox_to_anchor=(1.02, 0.5),
        loc="center left",
        frameon=True,
        framealpha=0.95,
        edgecolor="#cbd5e1",
        fontsize=9.0,
        title=rf"9 trọng số ${symbol_tex}$",
        title_fontsize=9.5,
    )

    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=300, bbox_inches="tight")
    plt.close(fig)
    lines.append("")
    return lines


def plot_combined_pair(
    t: np.ndarray,
    data: dict[str, np.ndarray],
    out_png: Path,
) -> None:
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10.0,
        "axes.titlesize": 11.0,
        "axes.titleweight": "bold",
        "axes.labelsize": 10.5,
    })

    fig, axes = plt.subplots(1, 2, figsize=(14.5, 5.2), dpi=300)
    fig.patch.set_facecolor("white")

    specs = [
        (axes[0], "wp", "p", "(a) Thời gian [s]", "Mạch vòng vị trí ($W_p$)"),
        (axes[1], "we", "e", "(b) Thời gian [s]", "Mạch vòng thái độ ($W_e$)"),
    ]
    for ax, prefix, letter, xlabel, sub in specs:
        sym = f"W_{letter}"
        all_norm = []
        for i in range(9):
            raw = data[f"{prefix}{i}"]
            w0 = raw[0]
            norm = raw / w0 if abs(w0) > 1e-12 else raw
            all_norm.append(norm)
            ax.plot(t, norm, lw=1.6, color=MATLAB_COLORS[i], label=rf"$W_{{{letter},{i+1}}}$")
        stacked = np.vstack(all_norm)
        ymin, ymax = float(np.min(stacked)), float(np.max(stacked))
        span = max(ymax - ymin, 1e-5)
        ax.set_ylim(ymin - 0.12 * span, ymax + 0.12 * span)
        ax.set_xlim(0.0, float(t[-1]))
        ax.axhline(1.0, color="#94a3b8", ls=":", lw=0.9, zorder=1)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(rf"${sym}(t) / {sym}(0)$")
        ax.set_title(sub, pad=8)
        ax.tick_params(direction="in", top=True, right=True)
        ax.grid(True, linestyle="-", color="#cbd5e1", alpha=0.45)
        ax.legend(
            loc="best", ncol=3, frameon=True, framealpha=0.92,
            edgecolor="#cbd5e1", fontsize=8.0, columnspacing=0.9, handlelength=1.4,
        )

    fig.suptitle(
        "Hình 2.4. Sự hội tụ trọng số mạng nơ-ron Critic-Only (chuẩn hóa $W(t)/W(0)$) — Không nhiễu",
        fontsize=12.5, fontweight="bold", y=0.98,
    )
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.93])
    fig.savefig(out_png, dpi=300, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    data_dir = root / "logs" / "figure8_disturbance"
    mirror_dir = root / "DroneHITL" / "logs" / "figure8_disturbance"

    csv_path = data_dir / "data_rl_weights_no_disturb.csv"
    data = load_weights_csv(csv_path)
    t = data["time_s"]

    summary: list[str] = [f"Samples: {len(t)} | Duration: {t[-1]:.2f}s", ""]
    summary += plot_single_group(
        t, data, "wp", "p",
        "Hình 2.4. Hội tụ trọng số mạng nơ-ron mạch vòng vị trí ($W_p$) — Không nhiễu",
        "(a) Thời gian [s]",
        data_dir / "hinh24_wp_khong_nhieu.png",
    )
    summary += plot_single_group(
        t, data, "we", "e",
        "Hình 2.4 (b). Hội tụ trọng số mạng nơ-ron mạch vòng thái độ ($W_e$) — Không nhiễu",
        "(b) Thời gian [s]",
        data_dir / "hinh24_we_khong_nhieu.png",
    )
    plot_combined_pair(t, data, data_dir / "hinh24_wp_we_khong_nhieu.png")

    summary_path = data_dir / "rl_weights_summary.txt"
    summary_path.write_text("\n".join(summary), encoding="utf-8")
    print(f"Saved plots and summary in: {data_dir}")

    mirror_dir.mkdir(parents=True, exist_ok=True)
    for item in data_dir.iterdir():
        if item.is_file():
            shutil.copy2(item, mirror_dir / item.name)
    print(f"Synced outputs to: {mirror_dir}")


if __name__ == "__main__":
    main()
