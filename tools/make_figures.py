"""Figures for the README: python tools/make_figures.py (needs results/monte_carlo.csv)"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from boosterlanding import montecarlo, telemetry
from boosterlanding.vehicle import CDA_M

OUT = Path(__file__).parent.parent / "docs"
INK, BLUE, FLAME, SOFT = "#14213d", "#35539e", "#d9480f", "#8390a8"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": SOFT, "axes.labelcolor": INK, "text.color": INK, "xtick.color": INK, "ytick.color": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 160})


def descents():
    fig, axes = plt.subplots(1, 3, figsize=(9.6, 3.5), sharey=True, constrained_layout=True)
    for ax, (name, r) in zip(axes, telemetry.predict(CDA_M).items()):
        ax.plot(r["v"], r["h"] / 1000, "o", ms=3.2, color=BLUE, alpha=0.75, label="webcast telemetry")
        ax.plot(r["v_model"], r["h_model"] / 1000, color=FLAME, lw=2, label="predicted")
        ax.set_title(f"{name}\nlargest speed error {r['max_err']:.1f}%", loc="left", fontsize=10)
        ax.set_xlabel("speed, m/s")
    axes[0].set_ylabel("altitude, km")
    axes[0].legend(frameon=False, loc="lower right")
    fig.savefig(OUT / "telemetry.png")


def scatter():
    rows = [r for r in montecarlo.read() if int(r["ok"])]
    y, z = (np.array([float(r[k]) for r in rows]) for k in ("y", "z"))
    good = np.array([int(r["good"]) for r in rows], bool)
    s = montecarlo.summary(rows)
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.6, 4.6), constrained_layout=True)
    a.add_patch(plt.Rectangle((-45.5, -26), 91, 52, fc="#eef1f6", ec=SOFT))
    a.add_patch(plt.Circle((0, 0), montecarlo.GOOD["miss"], fc="none", ec=SOFT, ls="--"))
    a.plot(y[good], z[good], "o", ms=4, color=BLUE, alpha=0.7, label="inside the limits")
    a.plot(y[~good], z[~good], "o", ms=5, color=FLAME, label="outside")
    a.set(aspect="equal", xlim=(-52, 52), ylim=(-52, 52), xlabel="along the approach, m", ylabel="across, m")
    a.set_title(f"{int(good.sum())} of {len(rows)} flights inside the limits", loc="left", fontsize=10)
    a.legend(frameon=False, loc="upper left")
    m = np.sort([float(r["miss"]) for r in rows])
    b.plot(m, np.arange(1, len(m) + 1) / len(m) * 100, color=BLUE, lw=2)
    for q, k in ((50, "miss_median"), (95, "miss_p95")):
        b.plot([0, s[k], s[k]], [q, q, 0], color=SOFT, lw=1, ls=":")
        b.annotate(f"{q}% within {s[k]:.1f} m", (s[k], q), xytext=(8, -12), textcoords="offset points")
    b.set(xlabel="distance from the centre, m", ylabel="share of flights, %", xlim=(0, None), ylim=(0, 101))
    fig.savefig(OUT / "scatter.png")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    descents()
    scatter()
