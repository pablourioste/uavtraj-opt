"""Animated comparison of one mission from a cold and from a warm start.

Runs on the output of the UC-08 driver for the same mission with
pipeline.seed = "cold" and "warm":

    python utils/animate_warmstart.py COLD_DIR WARM_DIR --out warmstart_cover.gif
"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

BG, INK, MUTED, GRID = "#0f1720", "#e8eef4", "#8a9aab", "#263442"
ZONE, COLD, WARM, GUESS = "#eb6263", "#e76624", "#338ced", "#8a9aab"


def table(path):
    with open(path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("cold", type=Path)
    ap.add_argument("warm", type=Path)
    ap.add_argument("--case", type=Path, required=True, help="case JSON, for the zones")
    ap.add_argument("--out", type=Path, default=Path("warmstart_cover.gif"))
    ap.add_argument("--frames", type=int, default=55)
    a = ap.parse_args()

    mission = json.loads(a.case.read_text(encoding="utf-8"))["missions"][0]
    mid = mission["id"]
    report = {k: json.loads((d / "report.json").read_text(encoding="utf-8"))[0] for k, d in (("cold", a.cold), ("warm", a.warm))}
    runs = [
        ("Cold start: straight line", COLD, table(a.cold / f"{mid}_ws.csv"), table(a.cold / f"{mid}_uf.csv"), report["cold"]["uf"]),
        ("Warm start: Hybrid A* path", WARM, table(a.warm / f"{mid}_ws.csv"), table(a.warm / f"{mid}_uf.csv"), report["warm"]["uf"]),
    ]

    fig = plt.figure(figsize=(12, 5.4), dpi=80, facecolor=BG)
    movers = []
    path = runs[1][3]["y"] / 1e3
    low, high = min(path.min(), -0.2) - 0.8, max(path.max(), 0.2) + 0.2  # window around the solution
    for i, (title, color, guess, opt, stage) in enumerate(runs):
        ax = fig.add_axes([0.01 + 0.5 * i, 0.08, 0.48, 0.70], facecolor=BG)
        for z in mission["nfz"]:
            p = np.array(z["polygon"]) / 1e3
            ax.fill(p[:, 0], p[:, 1], facecolor=ZONE, alpha=0.30, edgecolor=ZONE, lw=1.2)
        ax.plot(guess["x"] / 1e3, guess["y"] / 1e3, color=GUESS, lw=1.6, ls=(0, (4, 3)))
        end = mission["end"]
        for (px, py), name in (((0, 0), "A"), ((end[0] / 1e3, end[1] / 1e3), "B")):
            ax.plot(px, py, "o", color=INK, ms=6, zorder=5)
            ax.text(px, py + 0.13, name, color=INK, fontsize=13, weight="bold", ha="center")
        ax.set(xlim=(-0.35, 4.35), ylim=(low, high))
        ax.set_aspect("equal")
        ax.axis("off")
        fig.text(0.03 + 0.5 * i, 0.91, title, color=INK, fontsize=15, weight="bold")
        ok = stage["ok"]
        verdict = (f"Solved in {stage['iterations']} iterations, every constraint verified" if ok
                   else f"No solution: IPOPT stops at an infeasible point after {stage['iterations']} iterations")
        fig.text(0.03 + 0.5 * i, 0.84, verdict, color=color, fontsize=11)
        line, = ax.plot([], [], color=color, lw=3)
        plane, = ax.plot([], [], "o", color="white", mec=color, mew=2, ms=10, zorder=6)
        movers.append((line, plane, opt, ok, ax, color))
    fig.text(0.03, 0.035, "dashed: initial guess    red: no-fly zones    solid: result of the optimiser", color=MUTED, fontsize=10)

    for line, plane, opt, ok, ax, color in movers:
        if not ok:  # the last iterate is not a flight: draw it still, dotted
            ax.plot(opt["x"] / 1e3, opt["y"] / 1e3, color=color, lw=2, ls=":")

    frames = []
    for k in list(range(a.frames)) + [a.frames - 1] * 14:
        for line, plane, opt, ok, _, _ in movers:
            if ok:
                t = np.linspace(0, opt["t"][-1] * k / (a.frames - 1), 160)
                x, y = np.interp(t, opt["t"], opt["x"]) / 1e3, np.interp(t, opt["t"], opt["y"]) / 1e3
                line.set_data(x, y)
                plane.set_data([x[-1]], [y[-1]])
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3]))
    palette = frames[-1].quantize(96)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(a.out, save_all=True, append_images=frames[1:], duration=70, loop=0)
    print(a.out)


if __name__ == "__main__":
    main()
