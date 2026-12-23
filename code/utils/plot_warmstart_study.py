"""Figures and summary of the warm-start study (see make_warmstart_study.py).

    python utils/plot_warmstart_study.py [--out DIR] [--csv FILE]

A run counts as solved only if IPOPT converged and the independent verification
found every constraint and bound satisfied.
"""

import argparse
import csv
import json
import statistics
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT / "output/study"
FAMILIES = [
    ("zones", "Compact no-fly zones", "zones"),
    ("walls", "Long walls across the route", "walls"),
    ("waypoints", "Zigzag waypoints", "waypoints"),
    ("mixed", "Waypoints + 2 zones", "waypoints"),
]
STAGES = [("UF", "COLD>UF", "WS>UF"), ("FC", "COLD>FC", "WS>UF>FC")]
COLD, WARM, INK, MUTED, GRID = "#f47230", "#257de0", "#191919", "#666666", "#e6e6e6"


def solved(record):
    stages = [record["uf"], record["fc"]]
    return all(s["ok"] for s in stages if s["ran"])


def load():
    """One row per family, level and stage."""
    rows = []
    for family, _, _ in FAMILIES:
        for folder in sorted(STUDY.glob(f"{family}_*"), key=lambda p: int(p.name.split("_")[1])):
            by = {}
            for r in json.loads((folder / "benchmark.json").read_text(encoding="utf-8")):
                by.setdefault(r["pipeline"], {})[r["mission"]] = r
            for stage, cold, warm in STAGES:
                key = stage.lower()
                a, b = by[cold], by[warm]
                both = [m for m in a if solved(a[m]) and solved(b[m])]
                gain = [100 * (a[m][key]["objective"] / b[m][key]["objective"] - 1) for m in both]
                rows.append({
                    "family": family, "level": int(folder.name.split("_")[1]), "stage": stage, "missions": len(a),
                    "cold_solved": sum(map(solved, a.values())), "warm_solved": sum(map(solved, b.values())),
                    "both_solved": len(both),
                    "cold_median_iter": statistics.median(a[m][key]["iterations"] for m in both) if both else "",
                    "warm_median_iter": statistics.median(b[m][key]["iterations"] for m in both) if both else "",
                    "warm_better_1pct": sum(g > 1 for g in gain), "cold_better_1pct": sum(g < -1 for g in gain),
                    "cold_median_total_ms": round(statistics.median(r["total_ms"] for r in a.values())),
                    "warm_median_total_ms": round(statistics.median(r["total_ms"] for r in b.values())),
                })
    return rows


def style(ax, title, subtitle):
    ax.set_title(f"{title}\n", loc="left", fontsize=13, color=INK, weight="bold")
    ax.text(0, 1.03, subtitle, transform=ax.transAxes, fontsize=10, color=MUTED)
    ax.grid(axis="y", color=GRID, zorder=0)
    ax.tick_params(length=0)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)


def plot_study(rows, out):
    """Point-mass stage: missions solved per family, iterations and better optima per waypoint count."""
    plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#cccccc", "xtick.color": MUTED, "ytick.color": MUTED,
                         "axes.labelcolor": MUTED})
    uf = [r for r in rows if r["stage"] == "UF"]
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(14.5, 4.9), gridspec_kw={"width_ratios": [1.6, 1, 1]})

    for k, (family, _, _) in enumerate(FAMILIES):
        data = [r for r in uf if r["family"] == family]
        total = sum(r["missions"] for r in data)
        for shift, key, color in ((-0.2, "cold_solved", COLD), (0.2, "warm_solved", WARM)):
            n = sum(r[key] for r in data)
            a.bar(k + shift, 100 * n / total, 0.36, color=color, zorder=2)
            a.text(k + shift, 100 * n / total + 2, f"{n}/{total}", ha="center", color=INK, fontsize=8.5)
    a.set_xticks(range(len(FAMILIES)), ["compact\nzones", "long\nwalls", "waypoints", "waypoints\n+ 2 zones"])
    a.set_ylim(0, 112)
    style(a, "Does it find a solution?", "missions solved [%]")

    wp = [r for r in uf if r["family"] == "waypoints"]
    x = [r["level"] for r in wp]
    for key, color, name in (("cold_median_iter", COLD, "cold"), ("warm_median_iter", WARM, "warm")):
        y = [r[key] for r in wp]
        b.plot(x, y, "-o", color=color, lw=2, ms=7, zorder=3)
        b.text(x[-1] + 0.12, y[-1], f"{name}: {y[-1]:.0f}", color=INK, va="center", fontsize=10)
    b.set(xlim=(0.7, 6.4), ylim=(0, None), xticks=x, xlabel="number of waypoints")
    style(b, "How hard does it work?", "median IPOPT iterations")

    for k, r in enumerate(wp):
        share = 100 * r["warm_better_1pct"] / r["both_solved"]
        c.bar(k, share, 0.55, color=WARM, zorder=2)
        c.text(k, share + 2, f"{r['warm_better_1pct']}/{r['both_solved']}", ha="center", color=INK, fontsize=9)
    c.set_xticks(range(len(wp)), [str(v) for v in x])
    c.set(ylim=(0, 112), xlabel="number of waypoints")
    style(c, "Is the solution better?", "warm optimum at least 1 % cheaper [% of missions]")

    handles = [plt.Rectangle((0, 0), 1, 1, color=v) for v in (COLD, WARM)]
    fig.legend(handles, ["Cold start (straight line)", "Warm start (Hybrid A* + guidance)"], loc="lower center",
               ncol=2, frameon=False, fontsize=11)
    fig.tight_layout(rect=(0, 0.07, 1, 1), w_pad=3)
    fig.savefig(out / "warmstart_study.png", dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=ROOT / "output/figures")
    ap.add_argument("--csv", type=Path, default=STUDY / "summary.csv")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rows = load()
    with open(args.csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    plot_study(rows, args.out)
    for r in rows:
        print("{family:10s}{level:2d} {stage}  solved cold {cold_solved:2d} warm {warm_solved:2d} of {missions}  "
              "iter {cold_median_iter}/{warm_median_iter}  better {cold_better_1pct}/{warm_better_1pct}  "
              "total_ms {cold_median_total_ms}/{warm_median_total_ms}".format(**r))


if __name__ == "__main__":
    main()
