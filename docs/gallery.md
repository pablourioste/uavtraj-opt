# Results gallery

Real terrain, real airspace, two real aircraft models and a simulator validation: this page shows what the trajectory-optimisation framework of this project produces on realistic missions.

!!! note "What is and is not here"
    The figures below come from the full optimiser developed in the thesis, whose source code is **not** published (see [About the code](https://github.com/pablourioste/uavtraj-opt#about-the-code)). This page only contains **results, figures and a description**. The code you can run from this repository is the clean-room implementation in [`code/`](code/index.md) with a generic aircraft.

![What goes in and what comes out of the solver](assets/figures/gallery/context_flow.png)

## 1. How it works

![The four stages of the pipeline](assets/figures/gallery/pipeline_stages.png)

1. **Hybrid A\*** finds a geometric path around restricted airspace.
2. **Inverse dynamics** turns it into speeds, attitude and thrust that can be flown.
3. **UF**: fast point-mass (3-DoF) optimisation of that path.
4. **FC**: full 6-DoF optimisation with every control surface.

The stages use direct collocation, exact Jacobian and Hessian by automatic differentiation (CppAD) and IPOPT. Moving from dense to sparse derivative drivers made the six Spain missions below solve **3.2–4.2× faster** (benchmark cases E01–E06) and use about **6–8× less peak memory**.

![Solve time with dense and with sparse derivatives](assets/figures/gallery/perf_speedup_sparse_derivatives.png)
![Peak memory with dense and with sparse derivatives](assets/figures/gallery/perf_memory_sparse_derivatives.png)

<p><sub>Machine-dependent timings from the project's benchmark; the figures compare the same cases before and after the change.</sub></p>

![Pipeline animation](assets/figures/gallery/pipeline_build.gif)

## 2. Terrain and airspace modelling

The Spain missions use public data only :

| Layer | Source |
|---|---|
| Terrain | Copernicus GLO-90 digital elevation model |
| Airspace (no-fly zones) | ENAIRE restricted-area volumes, with a vertical extent |
| Runways | AIP threshold coordinates |
| Operating area | geofence (dashed green in the maps) |

The solver plans with a safety margin of 200 m around the zones. Terrain clearance is measured under the flown track, not only at the nodes.

![Legend](assets/figures/gallery/spain_legend.png)

## 3. The aircraft

Both aircraft were added with public parameters (POH, JSBSim data, NASA Langley SIDPAC for the Twin Otter), so the planner uses the same envelope that the simulator flies.

| Model | Type | MTOW | Cruise / stall / V<sub>NE</sub> | FlightGear aircraft |
|---|---|---:|---:|---|
| Cessna 172P (`C172P`) | single piston, 160 hp, 4 seats | 1 089 kg | 56.6 / 24.2 / 81.3 m/s | `c172p` |
| DHC-6 Twin Otter (`DHC6`) | twin turboprop, 2 × 620 shp, STOL | 5 670 kg | 77.2 / 38.1 / 83.9 m/s | `dhc6` |

<p align="center">
  <img src="assets/photos/cessna_172.jpg" width="48%" alt="A Cessna 172 (Reims F172G) in flight"> <img src="assets/photos/dhc6_twin_otter.jpg" width="48%" alt="A DHC-6-300 Twin Otter on floats in flight">
</p>
<p align="center"><sub>Left: Cessna 172 (a Reims F172G; the simulated model is the 172P), photo by Adrian Pingstone, public domain, <a href="https://commons.wikimedia.org/wiki/File:G-BGMP_Reims_F172_@Cotswold_Airport,_July_2005.jpg">Wikimedia Commons</a>. Right: DHC-6-300 Twin Otter (floatplane version), photo by Anna Zvereva, <a href="https://creativecommons.org/licenses/by-sa/2.0/">CC BY-SA 2.0</a>, <a href="https://commons.wikimedia.org/wiki/File:Nordic_Seaplanes,_HB-LWB,_De_Havilland_Canada_DHC-6-300_Twin_Otter_(52343262621).jpg">Wikimedia Commons</a>. Details in <a href="https://github.com/pablourioste/uavtraj-opt/blob/main/docs/assets/photos/ATTRIBUTION.md">ATTRIBUTION.md</a>.</sub></p>

The FlightGear screenshot in section 5 shows the C172P in the simulator.

## 4. Real missions in Spain

Minimum-time missions unless noted. N is the number of collocation nodes. All hard no-fly zones and the geofence are respected, and the route stays at least 180 m above terrain.

| Mission | Aircraft | Objective | N | Time | Distance | Fuel |
|---|---|---|---:|---:|---:|---:|
| E01 Costa da Morte coastal patrol | C172P | min. time | 296 | 47.4 min | 196.0 km | 26.3 kg |
| E02 Pyrenees | DHC-6 | min. time | 127 | 23.9 min | 119.3 km | 88.4 kg |
| E02 Pyrenees | DHC-6 | min. fuel | 127 | 37.7 min | 118.2 km | 57.2 kg |
| E05 Canary Islands | DHC-6 | min. time | 120 | 12.8 min | 63.6 km | 47.2 kg |
| E05 Canary Islands | DHC-6 | min. fuel | 120 | 18.1 min | 56.3 km | 24.0 kg |
| E06 Rías Baixas patrol, Santiago → Vigo | C172P | min. time | 118 | 26.7 min | 109.1 km | 14.6 kg |

<small>Missions E03 and E04 use another aircraft model and are not shown here.</small>

### E01 · Costa da Morte (C172P, 196 km)

<p align="center"><img src="assets/figures/gallery/E01_map.png" width="48%"> <img src="assets/figures/gallery/E01_profile.png" width="48%"></p>

![E01 mission animation](assets/figures/gallery/E01_mission_C172P.gif)

### E02 · Pyrenees (DHC-6): minimum time vs minimum fuel

Same route, same aircraft; only the objective changes. Flying slower costs **58 % more time** and saves **35 % of the fuel**.

![E02 time vs fuel](assets/figures/gallery/E02_time_vs_fuel.png)
![E02 race animation](assets/figures/gallery/E02_min_time_vs_min_fuel_DHC6.gif)

### E05 · Canary Islands (DHC-6)

![E05 mission animation](assets/figures/gallery/E05_mission_DHC6.gif)

<p align="center"><img src="assets/figures/gallery/E05_map.png" width="40%"> <img src="assets/figures/gallery/E05_time_vs_fuel.png" width="55%"></p>

### E06 · Rías Baixas (C172P, 109 km)

<p align="center"><img src="assets/figures/gallery/E06_map.png" width="48%"> <img src="assets/figures/gallery/E06_profile.png" width="48%"></p>

![E06 mission animation](assets/figures/gallery/E06_mission_C172P.gif)

## 5. Validation with JSBSim and FlightGear

**What was validated, exactly.**

- **JSBSim 6-DoF, closed loop (numerical validation).** JSBSim is the open-source flight-dynamics engine behind FlightGear. Its own aircraft model and its **own built-in autopilot** follow the planned trajectory; nothing of the planner is in the loop. Telemetry at 2 Hz is compared sample by sample with the plan.
- **FlightGear 3-D replay (visual check).** The planned trajectory is replayed in FlightGear's scenery (`fdm=null`, kinematic) to check geometry, attitude and terrain clearance by eye. This is shown for **E06 only**. A mode that uses FlightGear's internal autopilot exists in the tools, but **no numerical results from it are published here**.

Pass criteria: cross-track error ≤ 350 m (max), altitude error ≤ 100 m (max), arrival ≤ 500 m from the destination, no entry into restricted airspace, terrain clearance and actuator saturation within limits.

### 26 base cases (C172P, no terrain)

**23 of 26 pass every criterion.** The 3 failures are brief entries into a no-fly zone by the simulator's autopilot (`nfz_02_single`, `nfz_04_two`, `nfzwp_02_nfz2_wp1`). The plan itself passes all checks; the tracking of the simulator's autopilot is what is imprecise near zones.

![Maximum cross-track and altitude error in the 26 base cases](assets/figures/gallery/jsbsim_error_margin_26_cases.png)
![Planned vs flown, three examples](assets/figures/gallery/jsbsim_altitude_speed_profiles.png)
![Top view, planned vs flown](assets/figures/gallery/jsbsim_map_overlay_simple_cases.png)

### Real missions flown by JSBSim (C172P)

| | E01 Costa da Morte | E06 Rías Baixas |
|---|---:|---:|
| Cross-track error, RMS / max | 29 / 147 m | 44 / 237 m |
| Altitude error, RMS | 11.5 m | 13.4 m |
| Airspeed error, RMS | 2.7 m/s | 3.1 m/s |
| Closest approach to published restricted airspace | 198 m | 279 m |
| Minimum terrain clearance (GLO-90) | 183 m | 297 m |
| Final distance to destination | 423 m | 429 m |
| Flight time, JSBSim / plan | 49.1 / 47.4 min | 27.2 / 26.7 min |
| Operational pass (published zones) | yes | yes |
| Strict evaluator (200 m planning margin) | **no** | **no** |

!!! warning "Reading the last two rows"
    With restricted airspace measured against the **published** volumes, both flights pass. Measured against the larger **planning** volumes (published + 200 m margin), the simulated flight enters them by a few samples, so the strict evaluator reports a failure. The follower, not the plan, is what is imprecise.

<p align="center"><img src="assets/figures/gallery/E01_plan_vs_jsbsim.png" width="49%"> <img src="assets/figures/gallery/E06_plan_vs_jsbsim.png" width="49%"></p>

### FlightGear replay (E06)

The same optimal trajectory flown through FlightGear's 3-D scenery at 10× real time, with synchronised map, altitude profile and telemetry.

![E06 replayed in FlightGear](assets/figures/gallery/E06_flightgear_replay.png)

### Limits found

The planner sometimes asks for climb rates the C172P cannot sustain (about 3.7 m/s at sea level); the 6-DoF autopilot then cannot follow the altitude profile. It is a lesson learned during the validation: the plan has to respect what the real aircraft can climb.

![Planned vs flown altitude when the climb rate is too high](assets/figures/gallery/lesson_climb_rate_limit_C172P.png)

## What is not shown

- Missions flown by the other two aircraft models of the full optimiser (a twin turboprop and a small UAV): their data is not public.
- The solver source code, the production mission formats and the autopilot export.
