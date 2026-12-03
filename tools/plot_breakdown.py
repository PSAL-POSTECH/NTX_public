"""Plots of Fig. 7b and Fig. 8."""
import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from plot_zeroloss import COLORS, GRID, INK  # noqa: E402  (same system colors as Fig. 6)

# Category colors of the paper's Fig. 8.
CATEGORY_COLORS = {
    "Retiring 1-4 insts": "#5B9BD5",
    "Retiring 5-8 insts": "#1F2A8C",
    "Pipeline bubble": "#A5A5A5",
    "ROB empty": "#4D4D4D",
    "Mem. bound (L1D blocked)": "#00B050",
    "Mem. bound (resp. wait)": "#C6E0B4",
    "Mem. bound (barrier)": "#548235",
    "Core bound": "#FFD966",
}
DARK = {"Retiring 5-8 insts", "ROB empty", "Mem. bound (barrier)"}


def plot_fig7b(spec, values, path):
    """values: {system: {"LSQ blocked": %, "Write barrier": %} or None}."""
    metrics = ["LSQ blocked", "Write barrier"]
    series = spec["series"]
    width = 0.8 / len(series)
    fig, ax = plt.subplots(figsize=(4.2, 3.0))
    top = 0.0
    for i, s in enumerate(series):
        xs = [m + (i - (len(series) - 1) / 2) * width for m in range(len(metrics))]
        v = values.get(s)
        if v is None:
            ax.plot(xs, [0] * len(xs), "x", color=COLORS.get(s), markersize=7, markeredgewidth=2, clip_on=False)
            ax.bar([], [], color=COLORS.get(s), label=s)
            continue
        ys = [v[m] for m in metrics]
        top = max(top, max(ys))
        ax.bar(xs, ys, width=width * 0.9, color=COLORS.get(s), label=s, zorder=2)
        if s in spec.get("label_series", []):
            for x, y in zip(xs, ys):
                ax.text(x, y + 0.3, f"{y:.2f}", ha="center", va="bottom", fontsize=8, color=COLORS.get(s))
    ax.set_xticks(range(len(metrics)))
    ax.set_xticklabels(metrics, color=INK)
    ax.set_ylim(0, max(15, math.ceil(top / 5) * 5))   # 0-15 % as in the paper unless a value is larger
    ax.set_ylabel("Stalled cycles\n(% of total)", color=INK)
    ax.grid(axis="y", color=GRID, linewidth=0.8, zorder=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.legend(ncol=2, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, fontsize=8)
    ax.set_title(spec["title"], color=INK, fontsize=9, pad=50)
    fig.savefig(path, bbox_inches="tight", dpi=200)
    plt.close(fig)


def plot_fig8(spec, values, categories, path):
    """values: {system: {category: %} or None}; rows drawn top to bottom in spec order."""
    rows = spec["rows"]
    fig, ax = plt.subplots(figsize=(7.5, 0.55 * len(rows) + 1.4))
    for i, s in enumerate(rows):
        y = len(rows) - 1 - i
        v = values.get(s)
        if v is None:
            ax.text(1, y, "no data", va="center", color=INK, fontsize=8)
            continue
        left = 0.0
        for c in categories:
            w = v[c]
            ax.barh(y, w, left=left, height=0.6, color=CATEGORY_COLORS[c], edgecolor="white", linewidth=0.5,
                    label=c if i == 0 else None, zorder=2)
            if w >= 4:
                ax.text(left + w / 2, y, f"{w:.2f}", ha="center", va="center", fontsize=7,
                        color="white" if c in DARK else INK)
            left += w
    for c in categories:                      # legend entries even if the first row is missing
        if not any(values.get(s) for s in rows[:1]):
            ax.barh([], [], color=CATEGORY_COLORS[c], label=c)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels(list(reversed(rows)), color=INK)
    ax.set_xlim(0, 100)
    ax.set_xlabel("Cycle breakdown (%)", color=INK)
    ax.grid(axis="x", color=GRID, linewidth=0.8, zorder=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.legend(ncol=4, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, fontsize=7)
    ax.set_title(spec["title"], color=INK, fontsize=9, pad=36)
    fig.savefig(path, bbox_inches="tight", dpi=200)
    plt.close(fig)
