# Warm-start study: when does it pay off?

!!! abstract "Summary"
    320 random missions, each solved from a cold and from a warm start. With long walls across the route, the cold start solves 0 of 60 missions and the warm start 60 of 60. With several waypoints, the warm start needs fewer iterations and usually finds a cheaper optimum. With compact no-fly zones it brings no benefit.

![Warm-start study](../assets/figures/code/warmstart_study.png)

## The question

The [thesis benchmark](../14-results-warmstart.md) shows on 8 scenarios that the warm start makes the solver robust. The four missions of [UC-09](examples.md#uc-09-warm-start-benchmark) are easier, and there a cold start also converges. This study uses the public code to find out **which missions need the warm start**.

## Set-up

All missions fly 4 km at 300 m with the generic UAV, for minimum fuel (α = 1), with 60 nodes per stage. There are 20 missions per level:

| Family | What is random | Levels |
|---|---|---|
| Compact zones | size, position and rotation of the zones; there is always a passage between them | 0, 1, 2, 3, 4, 6 zones |
| Long walls | position, thickness and tip of each wall; every wall closes the straight route and ends 1600 m to one side | 1, 2, 3 walls |
| Waypoints | lateral offset of 200 to 700 m, to either side | 1, 2, 3, 5 waypoints |
| Waypoints + 2 zones | both of the above | 1, 2, 3 waypoints |

- **Cold start:** a straight line from start to goal at constant speed.
- **Warm start:** a Hybrid A\* path flown by the guidance laws. For the 6-DoF stage (FC), the warm pipeline goes through the point-mass optimum (`WS>UF>FC`), and the cold one starts FC from the straight line.
- **Solved** means that IPOPT converged **and** the independent verification found every constraint and bound satisfied.
- **Nothing is discarded.** The seed was fixed before the runs, and every generated mission is counted.

## Point-mass stage (UF)

| Family | Number | Solved, cold | Solved, warm | Iterations, cold | Iterations, warm | Warm / cold optimum ≥ 1 % cheaper |
|---|---:|---:|---:|---:|---:|---:|
| Compact zones | 0 | 20/20 | 20/20 | 92 | 119 | 0 / 0 |
| Compact zones | 1 | 20/20 | 20/20 | 80 | 102 | 0 / 0 |
| Compact zones | 2 | 20/20 | 20/20 | 95 | 92 | 1 / 1 |
| Compact zones | 3 | 20/20 | 20/20 | 87 | 88 | 1 / 0 |
| Compact zones | 4 | 20/20 | 20/20 | 88 | 96 | 2 / 0 |
| Compact zones | 6 | 20/20 | 20/20 | 84 | 92 | 1 / 0 |
| Long walls | 1 | 0/20 | 20/20 | – | – | – |
| Long walls | 2 | 0/20 | 20/20 | – | – | – |
| Long walls | 3 | 0/20 | 20/20 | – | – | – |
| Waypoints | 1 | 20/20 | 20/20 | 86 | 92 | 2 / 0 |
| Waypoints | 2 | 20/20 | 20/20 | 104 | 81 | 4 / 0 |
| Waypoints | 3 | 20/20 | 20/20 | 175 | 100 | 13 / 0 |
| Waypoints | 5 | 18/20 | 20/20 | 508 | 162 | 17 / 0 |
| Waypoints + 2 zones | 1 | 20/20 | 20/20 | 94 | 98 | 5 / 0 |
| Waypoints + 2 zones | 2 | 20/20 | 20/20 | 102 | 102 | 9 / 0 |
| Waypoints + 2 zones | 3 | 20/20 | 20/20 | 127 | 110 | 15 / 0 |

Iterations are medians over the missions that both starts solve.

## Rigid-body stage (FC)

| Family | Number | Solved, cold | Solved, warm | Iterations, cold | Iterations, warm | Warm / cold optimum ≥ 1 % cheaper |
|---|---:|---:|---:|---:|---:|---:|
| Compact zones | 0 | 20/20 | 20/20 | 75 | 73 | 0 / 0 |
| Compact zones | 1 | 20/20 | 20/20 | 98 | 88 | 1 / 0 |
| Compact zones | 2 | 20/20 | 20/20 | 97 | 98 | 1 / 1 |
| Compact zones | 3 | 20/20 | 20/20 | 100 | 90 | 1 / 0 |
| Compact zones | 4 | 20/20 | 20/20 | 94 | 91 | 2 / 0 |
| Compact zones | 6 | 20/20 | 20/20 | 94 | 100 | 1 / 0 |
| Long walls | 1 | 0/20 | 20/20 | – | – | – |
| Long walls | 2 | 0/20 | 20/20 | – | – | – |
| Long walls | 3 | 0/20 | 20/20 | – | – | – |
| Waypoints | 1 | 20/20 | 20/20 | 107 | 94 | 0 / 0 |
| Waypoints | 2 | 20/20 | 20/20 | 122 | 99 | 5 / 0 |
| Waypoints | 3 | 20/20 | 20/20 | 174 | 106 | 13 / 0 |
| Waypoints | 5 | 20/20 | 20/20 | 334 | 134 | 19 / 0 |
| Waypoints + 2 zones | 1 | 20/20 | 20/20 | 119 | 97 | 5 / 0 |
| Waypoints + 2 zones | 2 | 20/20 | 20/20 | 154 | 105 | 9 / 0 |
| Waypoints + 2 zones | 3 | 20/20 | 20/20 | 214 | 106 | 16 / 0 |

## What it shows

- **Long walls: only the warm start works.** The straight line crosses the walls. For a node inside a long wall, the nearest way out is forwards or backwards, not around the end, so the solver gets no signal to leave the line. It stops at an infeasible point or runs out of iterations; in the mission of the animation, the last iterate is still on the straight line. The search settles which way to go before the optimiser starts.
- **Waypoints: less work and better optima.** With one waypoint both starts are equivalent. With five, the cold start needs three times the iterations, fails in 2 of 20 missions, and ends in a more expensive optimum in 17 of the 18 that it solves.
- **Compact zones: no benefit.** The optimiser slides around a small zone by itself. The warm start then only adds planning time: the optimum is at least 1 % cheaper in 5 of 120 missions, and more expensive in one.

In short, the warm start matters when the route involves a **decision** (which way around, in which order) that a gradient cannot take.

## Caveats

- **One cold start was tested,** the straight line. A cleverer guess without search could do better.
- **Waypoints are pinned to nodes, and the pinning follows the initial guess.** Cost, bounds and constraints are otherwise the same for both starts, but part of the better optima with waypoints comes from a better choice of nodes. That is an effect of the warm start in this formulation, not a property of the solver alone.
- **The search grid is coarser** than in UC-08 and UC-09 (50 m and 36 headings, against 20 m and 72). The fine grid runs out of its expansion limit behind long walls.
- **The families were chosen in two steps.** The compact zones came first and showed no difference; the other three were added to look for the missions where the start matters. All four are reported.
- **One aircraft, one objective, one machine.** The figures count iterations and solved missions, which do not depend on the speed of the machine; they do depend on the IPOPT version (3.11.9 here, with MUMPS).

## Reproduce it

From `code/`, with an IPOPT build:

```bash
python3 utils/make_warmstart_study.py
for f in output/study/cases/*.json; do ./build/ofc "$f"; done
python3 utils/plot_warmstart_study.py
```

Aggregated data, including total times: [`results/warmstart_study.csv`](https://github.com/pablourioste/uavtraj-opt/blob/main/results/warmstart_study.csv).
