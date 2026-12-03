"""Plots of the latency figures."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FixedLocator, NullFormatter  # noqa: E402

from plot_zeroloss import COLORS, GRID, INK  # noqa: E402  (same system colors as Fig. 6)


def legend_row_major(ax, series, ncol, **kw):
    """Legend filled row by row (matplotlib fills columns first), as in the paper."""
    handles, labels = ax.get_legend_handles_labels()
    by = dict(zip(labels, handles))
    rows = -(-len(series) // ncol)
    order = [series[r * ncol + c] for c in range(ncol) for r in range(rows) if r * ncol + c < len(series)]
    ax.legend([by[s] for s in order if s in by], [s for s in order if s in by], ncol=ncol, **kw)


def plot_zero_load(spec, values, path):
    """Fig. 9a. values: {(system, size): normalized end-host latency or None}."""
    series, sizes = spec["series"], spec["sizes"]
    width = 0.8 / len(series)
    fig, ax = plt.subplots(figsize=(3.6, 2.8))
    for i, s in enumerate(series):
        xs = [k + (i - (len(series) - 1) / 2) * width for k in range(len(sizes))]
        ys = [values.get((s, size)) for size in sizes]
        ax.bar([x for x, y in zip(xs, ys) if y is not None], [y for y in ys if y is not None],
               width=width * 0.85, color=COLORS.get(s), label=s, zorder=2)
        miss = [x for x, y in zip(xs, ys) if y is None]
        if miss:
            ax.plot(miss, [0] * len(miss), "x", color=COLORS.get(s), markersize=7, markeredgewidth=2, clip_on=False)
    ax.set_xticks(range(len(sizes)))
    ax.set_xticklabels([str(s) for s in sizes], color=INK)
    ax.set_xlabel("Packet size (B), end-host", color=INK)
    ax.set_ylim(0, 1.5)
    ax.set_yticks([0, 0.5, 1.0, 1.5])
    ax.set_ylabel(f"Latency norm. to {spec['reference']}", color=INK)
    ax.grid(axis="y", color=GRID, linewidth=0.8, zorder=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    legend_row_major(ax, series, 3, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, fontsize=7,
                     handlelength=1.2, columnspacing=0.8)
    ax.set_title(spec["title"], color=INK, fontsize=9, pad=36)
    fig.savefig(path, bbox_inches="tight", dpi=200)
    plt.close(fig)


def plot_p99(spec, curves, path):
    """Fig. 9b, 9c. curves: {system: {"points": [(Gbps, P99 us)], ...}}; P99 on a log axis clipped at spec["ylim"]."""
    series = spec["series"]
    fig, ax = plt.subplots(figsize=(3.6, 2.8))
    for s in series:
        pts = curves.get(s, {}).get("points", [])
        if pts:
            ax.plot([x for x, _ in pts], [y for _, y in pts], "-", color=COLORS.get(s), linewidth=1.8, label=s,
                    zorder=3 if s == "NTX" else 2)
        else:
            ax.plot([], [], "-", color=COLORS.get(s), linewidth=1.8, label=s)
    ax.set_yscale("log")
    ax.set_ylim(*spec["ylim"])
    ax.yaxis.set_major_locator(FixedLocator(spec["yticks"]))
    ax.yaxis.set_minor_formatter(NullFormatter())
    ax.set_yticklabels([str(t) for t in spec["yticks"]])
    ax.set_xlim(*spec["xlim"])
    ax.set_xticks(spec["xticks"])
    ax.set_xlabel("Offered load (Gbps)", color=INK)
    ax.set_ylabel("P99 latency (µs)", color=INK)
    ax.grid(axis="y", which="major", color=GRID, linewidth=0.8, zorder=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    legend_row_major(ax, series, 3, loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, fontsize=7,
                     handlelength=1.8, columnspacing=0.8)
    ax.set_title(spec["title"], color=INK, fontsize=9, pad=36)
    fig.savefig(path, bbox_inches="tight", dpi=200)
    plt.close(fig)
