"""Bar charts of the zero-loss throughput figures."""
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

# Colors of the paper's Fig. 6.
COLORS = {
    "RB_1024": "#8EB4E3",
    "RB_256": "#2E75B6",
    "RB (CXL.$)": "#1F3864",
    "BF-like": "#6BAFBF",
    "Enso (UP)": "#FFC000",
    "Enso (SP)": "#FFC000",
    "NTX": "#C00000",
}
INK, MUTED, GRID = "#222222", "#555555", "#DDDDDD"


def plot(spec, groups, cores, values, path):
    """groups: packet sizes (Fig. 10a, 10b: the workload); values: {(system, cores, group): value or ''} for every series."""
    if spec.get("group") == "workload":
        return plot_workload(spec, groups[0], cores, values, path)
    series = spec["series"]
    sizes = sorted(groups)

    fig, ax = plt.subplots(figsize=spec.get("figsize", (12, 3.2)))
    width = 0.8 / len(series)
    centers, labels, size_centers = [], [], []
    x = 0.0
    for size in sizes:
        first = x
        for c in cores:
            centers.append(x)
            labels.append(f"{c}c")
            x += 1.0
        size_centers.append(((first + x - 1.0) / 2, size))
        x += 0.5                                   # gap between packet sizes
    for i, system in enumerate(series):
        offs = (i - (len(series) - 1) / 2) * width
        xs, vals, missing = [], [], []
        for (size, c), cx in zip([(s, c) for s in sizes for c in cores], centers):
            v = values.get((system, c, size), "")
            if v == "" or v is None:
                missing.append(cx + offs)
                continue
            xs.append(cx + offs)
            vals.append(float(v))
        ax.bar(xs, vals, width=width * 0.9, color=COLORS.get(system), label=system, zorder=2)
        if missing:
            ax.plot(missing, [0] * len(missing), "x", color=COLORS.get(system), markersize=8,
                    markeredgewidth=2, zorder=3, clip_on=False)

    top = max(400, math.ceil(max(float(v) for v in values.values() if v not in ("", None)) / 100) * 100)
    ax.set_ylim(0, top)
    ax.set_yticks(range(0, top + 1, 100))
    ax.set_ylabel("Throughput (Gbps)", color=INK)
    ax.set_xlim(centers[0] - 0.6, centers[-1] + 0.6)
    ax.set_xticks(centers)
    ax.set_xticklabels(labels, color=INK)
    for cx, size in size_centers:
        ax.text(cx, -0.16, str(size), transform=ax.get_xaxis_transform(), ha="center", va="top", color=INK)
    ax.text(centers[0] - 0.6, -0.16, "Pkt. size (B)", transform=ax.get_xaxis_transform(),
            ha="right", va="top", color=MUTED)
    ax.grid(axis="y", color=GRID, linewidth=0.8, zorder=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ncol = spec.get("legend_columns", len(series))
    ax.legend(ncol=ncol, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, fontsize=9)
    legend_rows = math.ceil(len(series) / ncol)
    ax.set_title(spec["title"], color=INK, fontsize=10, pad=10 + 18 * legend_rows)
    fig.savefig(path, bbox_inches="tight", dpi=200)
    plt.close(fig)


def plot_workload(spec, group, cores, values, path):
    """Fig. 10a, 10b: one workload, one cluster per core count, y axis from the spec.
    values: {(system, cores, group): value or ''}."""
    series = spec["series"]
    fig, ax = plt.subplots(figsize=spec["figsize"])
    width = 0.8 / len(series)
    centers = list(range(len(cores)))
    for i, system in enumerate(series):
        offs = (i - (len(series) - 1) / 2) * width
        xs, vals, missing = [], [], []
        for c, cx in zip(cores, centers):
            v = values.get((system, c, group), "")
            if v == "" or v is None:
                missing.append(cx + offs)
                continue
            xs.append(cx + offs)
            vals.append(float(v))
        ax.bar(xs, vals, width=width * 0.9, color=COLORS.get(system), zorder=2)
        if missing:
            ax.plot(missing, [0] * len(missing), "x", color=COLORS.get(system), markersize=8,
                    markeredgewidth=2, zorder=3, clip_on=False)
    ax.set_ylim(*spec["ylim"])
    ax.set_yticks(spec["yticks"])
    ax.set_ylabel(spec["ylabel"], color=INK)
    ax.set_xlim(centers[0] - 0.6, centers[-1] + 0.6)
    ax.set_xticks(centers)
    ax.set_xticklabels([f"{c}c" for c in cores], color=INK)
    ax.grid(axis="y", color=GRID, linewidth=0.8, zorder=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    # legend from the series colors (a system without any bar keeps its entry), filled row by row
    ncol = spec.get("legend_columns", len(series))
    rows = math.ceil(len(series) / ncol)
    order = [series[r * ncol + c] for c in range(ncol) for r in range(rows) if r * ncol + c < len(series)]
    ax.legend([Patch(facecolor=COLORS.get(s)) for s in order], order, ncol=ncol, loc="lower center",
              bbox_to_anchor=(0.5, 1.0), frameon=False, fontsize=9)
    ax.set_title(spec["title"], color=INK, fontsize=10, pad=10 + 18 * rows)
    fig.savefig(path, bbox_inches="tight", dpi=200)
    plt.close(fig)
