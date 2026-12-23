# Canyon run

![A fast jet flies through a canyon along the optimised trajectory](../assets/figures/code/canyon_run.gif)

A demo of the point-mass stage: cross a winding canyon in minimum time. The walls are 42 no-fly zones, 960 m apart, each with a 40 m margin.

| | |
|---|---|
| Route | 24 km in 86.2 s |
| Speed | 220 m/s at the start, up to the 300 m/s limit |
| Height | from 300 m down to the 60 m floor |
| Bank | up to 73° (limit 78°) |
| Solver | 140 nodes, 63 IPOPT iterations, 2.4 s, plus 4.3 s for the Hybrid A* warm start |
| Clearance | at least 82 m beyond the margin |

The jet is a point mass with round, illustrative numbers. It is not a model of any real aircraft. The 6-DoF stage is not run here.

## Reproduce it

From `code/`, with the optimiser built:

```bash
python utils/make_canyon_case.py            # writes the case and the aircraft
./build/ofc data/cases/canyon_run.json      # solves it
pip install pyvista pillow matplotlib
python utils/render_canyon.py output/canyon --out canyon_run.gif
```

The terrain is only drawing: the optimiser sees the no-fly walls, and the cliffs are placed behind them. The aircraft is drawn 9 times its size so that it can be seen.
