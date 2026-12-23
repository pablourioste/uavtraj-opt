# Optimal 3D Trajectory Planning for a Fixed-Wing UAV

**Minimum-time and minimum-fuel trajectories around no-fly zones, made reliable by a good first guess: the warm start.**

[![code](https://github.com/pablourioste/uavtraj-opt/actions/workflows/code.yml/badge.svg)](https://github.com/pablourioste/uavtraj-opt/actions/workflows/code.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Solver](https://img.shields.io/badge/NLP-IPOPT-257de0)
[![License](https://img.shields.io/badge/license-PolyForm%20Noncommercial-yellow)](NOTICE.md)
![UPC](https://img.shields.io/badge/UPC-ESEIAAT-orange)

<p align="center">
  <img src="docs/assets/figures/code/canyon_run.gif" width="100%" alt="A fast jet flies low through a winding canyon, banking hard between the walls along the trajectory computed by the optimiser">
</p>
<p align="center"><sub>Minimum-time canyon run: 24 km in 86 s, 42 no-fly walls, banking up to 73°. Solved in 63 IPOPT iterations (2.4 s) by the public code in this repository. Point-mass model of an illustrative jet, drawn larger than life. <a href="docs/code/canyon-run.md">How to reproduce it</a>.</sub></p>

Bachelor's thesis (UPC-ESEIAAT) developed at **CIMNE** in collaboration with **Singular Aircraft**.

📄 **[Read the thesis (PDF)](thesis/Optimal_3D_Trajectory_Planning_Thesis_Urioste.pdf)** · 🌐 **[Documentation site](https://pablourioste.github.io/uavtraj-opt/)** · 🗺️ **[Results gallery](docs/gallery.md)**

> [!NOTE]
> **What this code is.** An **educational, simplified implementation** that shows how the method works and what it can do. I wrote it independently from the equations of my thesis, with a generic aircraft built from published data. The solver developed for Singular Aircraft is a separate, private product: the code here contains none of its source, settings or company data. Details: [scope](docs/code/index.md#scope) and [NOTICE](NOTICE.md).

## Why a warm start matters

A trajectory optimiser improves a guess. If the guess is a straight line through an obstacle, it may never find the way around. The warm start hands it a path that already goes around, flown by a model of the aircraft.

<p align="center">
  <img src="docs/assets/figures/code/warmstart_cover.gif" width="100%" alt="The same mission from two initial guesses. From a straight line IPOPT stops at an infeasible point; from a Hybrid A* path it finds the optimal trajectory around three walls">
</p>
<p align="center"><sub>The same mission, the same solver, two first guesses. Computed with the public code in this repository.</sub></p>

I measured when that pays off on **320 random missions**, each solved from a cold and from a warm start:

<p align="center">
  <img src="docs/assets/figures/code/warmstart_study.png" width="100%" alt="Missions solved from cold and warm starts, median IPOPT iterations, and share of missions with a cheaper optimum">
</p>

| Situation | Cold start | Warm start | Does it pay off? |
|---|---|---|---|
| **Long walls** to fly around | solves **0 of 60** | solves **60 of 60** | It makes the difference between a solution and none |
| **Five waypoints** | 18 of 20 solved, 508 iterations | 20 of 20 solved, 162 iterations | 3× fewer iterations, and a cheaper optimum in 17 of 18 |
| **Compact zones** | 120 of 120 solved | 120 of 120 solved | No: the straight line is good enough, and planning costs some time |

Point-mass stage; iterations are medians. Every mission generated is counted. Method, 6-DoF results and caveats: [warm-start study](docs/code/warmstart-study.md).

### In the thesis, on a real aircraft

The same idea on the **Flyox I**, a heavy amphibious UAV, in 8 scenarios:

| | Without the full warm start | With it |
|---|---:|---:|
| Point-mass problems solved | 5 of 8 | **8 of 8** |
| 6-DoF solve, zones + waypoint, minimum fuel | 48.8 s | **11.1 s** (4.4×) |
| 6-DoF solve, zones + waypoint, minimum time | 41.4 s | **10.8 s** (3.8×) |
| 6-DoF solve, waypoints only | no solution in 60 s | **11.9 s** |

The first row compares a straight-line start with the warm start. The others compare seeding the 6-DoF problem directly with passing through the point-mass optimum first. [Full benchmark](docs/14-results-warmstart.md).

## How it works

```mermaid
flowchart LR
    A[Mission<br/>zones, waypoints] --> B[Hybrid A*<br/>flyable path]
    B --> C[Guidance<br/>flown trajectory]
    C --> D[Point-mass<br/>optimum]
    D --> E[6-DoF<br/>optimum]
    E --> F[Independent<br/>verification]
```

1. **Search.** Hybrid A\* finds a path that respects the turn radius and the active zones.
2. **Fly it.** Guidance laws turn the path into states and controls that are dynamically consistent.
3. **Optimise twice.** Direct collocation and IPOPT solve a point-mass model first, then the rigid-body model from that optimum.
4. **Verify.** Every constraint is checked again outside the solver.

## Gallery

Results of the full solver on real terrain, real airspace and two real aircraft models.

| Minimum time against minimum fuel, Pyrenees | Patrol of the Rías Baixas |
|:---:|:---:|
| <img src="docs/assets/figures/gallery/E02_min_time_vs_min_fuel_DHC6.gif" alt="DHC-6 mission over the Pyrenees, minimum time against minimum fuel"> | <img src="docs/assets/figures/gallery/E06_mission_C172P.gif" alt="Cessna 172P patrol of the Rías Baixas"> |
| DHC-6: 23.9 min and 88.4 kg, or 37.7 min and 57.2 kg | Cessna 172P: 26.7 min, 109 km, 14.6 kg |

<p align="center">
  <a href="docs/gallery.md"><img src="docs/assets/figures/gallery/E06_flightgear_replay.png" width="100%" alt="The Rías Baixas mission replayed in FlightGear, with its performance panel"></a>
</p>
<p align="center"><sub>The same patrol replayed in FlightGear. In closed-loop JSBSim simulation, 23 of 26 base cases pass every criterion. <a href="docs/gallery.md">More missions, validation and limits</a>.</sub></p>

## Quick start

```bash
git clone https://github.com/pablourioste/uavtraj-opt.git
cd uavtraj-opt/code
sudo apt install cmake g++ coinor-libipopt-dev liblapack-dev libblas-dev pkg-config  # Linux / WSL
bash run.sh                                                  # build, tests, all examples, figures
./build/ofc data/cases/uc08_optimal_missions.json            # four optimal missions
```

On Windows, run `.\utils\install_ipopt.ps1` once and then `.\run.ps1`. To plan a mission with your own aircraft, follow the [tutorial](docs/guide/05-tutorial.md).

## Limitations

- **Real time:** in the thesis only the point-mass stage meets the 4 s target. The 6-DoF stage takes 4.5 to 12.9 s even with a warm start.
- **Local optima, offline planning, deterministic wind.** There is no closed-loop replanning yet.
- **The public code leaves out** terrain, geofences, real aircraft data and autopilot export.

## Documentation

| | |
|---|---|
| **Use it** | [Installation](docs/guide/01-installation.md) · [First run](docs/guide/02-first-run.md) · [Tutorial](docs/guide/05-tutorial.md) · [Input files](docs/guide/03-inputs.md) · [Troubleshooting](docs/guide/10-troubleshooting.md) |
| **Understand it** | [Problem](docs/01-problem.md) · [Optimal control](docs/05-ocp-theory.md) · [Transcription](docs/08-transcription.md) · [Warm start](docs/11-warm-start.md) · [Design decisions](docs/04-design-decisions.md) |
| **Results** | [Warm-start study](docs/code/warmstart-study.md) · [Thesis benchmark](docs/14-results-warmstart.md) · [Validation](docs/12-results-validation.md) · [Worked examples](docs/code/examples.md) · [Conclusions](docs/15-conclusions.md) |
| **Code** | [Architecture](docs/code/architecture.md) · [Formulation in code](docs/code/formulation.md) · [Aircraft format](docs/code/aircraft-format.md) · [Compact reference](code/README.md) |

```
code/      C++17 implementation, cases, tests     docs/      theory, user guide, figures
thesis/    full thesis (PDF)                      results/   benchmark tables (CSV)
```

## Citation and license

Cite with [CITATION.cff](CITATION.cff). Code, documentation and figures are free for noncommercial use, including study and research, under the [PolyForm Noncommercial License 1.0.0](LICENSE). Commercial use needs written permission. Exclusions and trademarks in [NOTICE](NOTICE.md). Supervised by Dr. Àlex Ferrer Ferré (CIMNE / UPC).

---

<sub>**Pablo Urioste** · Aerospace engineering, UPC-ESEIAAT · [GitHub](https://github.com/pablourioste) · [LinkedIn](https://www.linkedin.com/in/pablo-urioste-alarc%C3%B3n-239804235)<br>More projects: [NavierStokesSolver](https://github.com/pablourioste/NavierStokesSolver) · [SpaceAnalogs](https://github.com/pablourioste/SpaceAnalogs) · [OptiBalloonC](https://github.com/pablourioste/OptiBalloonC) · [atc-advisor](https://github.com/pablourioste/atc-advisor) · [Cubli](https://github.com/NiccoloTonetto/Cubli-Space-challenge-2026)</sub>
