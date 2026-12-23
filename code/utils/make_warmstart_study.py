"""Generate the case files of the warm-start study.

When does a warm start pay off? Four families of random 4 km missions, each at
several levels of difficulty:

    zones      0 to 6 compact no-fly zones scattered over the corridor
    walls      1 to 3 long no-fly zones across the route, open on one side
    waypoints  1 to 5 waypoints in a random zigzag
    mixed      1 to 3 waypoints plus two compact zones

The seed is fixed, every generated mission is kept, and all pipelines solve
identical problems. The cases use the UC-09 driver, so no solver code is
specific to the study.

    python utils/make_warmstart_study.py            # writes output/study/cases/
    for f in output/study/cases/*.json; do ./build/ofc "$f"; done
    python utils/plot_warmstart_study.py
"""

import argparse
import json
import math
import random
from pathlib import Path

FAMILIES = {"zones": (0, 1, 2, 3, 4, 6), "walls": (1, 2, 3), "waypoints": (1, 2, 3, 5), "mixed": (1, 2, 3)}
LENGTH = 4000.0  # start-goal distance [m]
MARGIN = 40.0  # zone margin [m]
GAP = 260.0  # free space between the circumscribed circles of two zones [m]
# Coarser search grid than UC-08/09: the 20 m grid runs out of expansions behind long walls.
PLANNER = {"cell_m": 50, "heading_bins": 36, "step_m": 60}
PIPELINES = ["COLD>UF", "WS>UF", "COLD>FC", "WS>UF>FC"]


def zone(rng, placed):
    """One quadrilateral in the corridor, or None if it does not fit."""
    radius = rng.uniform(180.0, 420.0)
    cx, cy = rng.uniform(750.0, LENGTH - 750.0), rng.uniform(-650.0, 650.0)
    if any(math.dist((cx, cy), (x, y)) < radius + r + GAP for x, y, r in placed):
        return None
    placed.append((cx, cy, radius))
    turn = rng.uniform(0.0, math.pi / 2)
    return [
        [round(cx + radius * math.cos(turn + a), 1), round(cy + radius * math.sin(turn + a), 1)]
        for a in (k * math.pi / 2 + rng.uniform(-0.25, 0.25) for k in range(4))
    ]


def scattered(rng, count, keep_out=()):
    """`count` compact zones that leave a passage around each other and around `keep_out` points."""
    while True:  # restart the layout when the zones do not fit
        placed, polygons = [(x, y, 0.0) for x, y in keep_out], []
        for _ in range(400):
            if len(polygons) == count:
                return polygons
            polygon = zone(rng, placed)
            if polygon:
                polygons.append(polygon)


def walls(rng, count):
    """Walls across the route, open alternately on the left and on the right."""
    side = rng.choice((-1, 1))
    polygons = []
    for k in range(count):
        x = LENGTH * (k + 1) / (count + 1) + rng.uniform(-120.0, 120.0)
        thick, tip = rng.uniform(80.0, 160.0), rng.uniform(350.0, 900.0)
        y0, y1 = sorted((side * tip, -side * 1600.0))
        polygons.append([[round(a, 1), round(b, 1)] for a, b in
                         ((x - thick, y0), (x + thick, y0), (x + thick, y1), (x - thick, y1))])
        side = -side
    return polygons


def zigzag(rng, count):
    """Waypoints evenly spread along the route, with a random lateral offset."""
    return [
        [round(LENGTH * (k + 1) / (count + 1), 1), round(rng.choice((-1, 1)) * rng.uniform(200.0, 700.0), 1)]
        for k in range(count)
    ]


def mission(rng, family, level, index):
    points, polygons = [], []
    if family == "zones":
        polygons = scattered(rng, level)
    elif family == "walls":
        polygons = walls(rng, level)
    else:
        points = zigzag(rng, level)
        if family == "mixed":
            polygons = scattered(rng, 2, points)
    return {
        "id": f"{family[:2].upper()}{level}-{index:02d}",
        "title": f"{family} {level}",
        "h0_m": 300, "climb_m": 0, "V_mps": 25, "bank_deg": 30,
        "start": [0, 0], "start_heading_deg": 0,
        "end": [LENGTH, 0], "end_heading_deg": 0,
        "nfz": [
            {"id": chr(65 + k), "polygon": p, "h_min_m": 0, "h_max_m": 1000, "margin_m": MARGIN}
            for k, p in enumerate(polygons)
        ],
        "waypoints": [{"id": f"WP{k + 1}", "position": p, "tolerance_m": 40} for k, p in enumerate(points)],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--per-level", type=int, default=20)
    ap.add_argument("--seed", type=int, default=2026)
    args = ap.parse_args()

    root = Path(__file__).resolve().parents[1]
    base = json.loads((root / "data/cases/uc09_warmstart_benchmark.json").read_text(encoding="utf-8"))
    base["pipeline"]["planner"].update(PLANNER)
    out = root / "output/study/cases"
    out.mkdir(parents=True, exist_ok=True)
    count = 0
    for f, (family, levels) in enumerate(FAMILIES.items()):
        for level in levels:
            rng = random.Random(1000 * args.seed + 100 * f + level)
            case = dict(base, pipelines=PIPELINES, output=f"output/study/{family}_{level}")
            case["missions"] = [mission(rng, family, level, i) for i in range(args.per_level)]
            (out / f"{family}_{level}.json").write_text(json.dumps(case, indent=1), encoding="utf-8")
            count += 1
    print(f"{count} case files, {args.per_level} missions each, in {out}")


if __name__ == "__main__":
    main()
