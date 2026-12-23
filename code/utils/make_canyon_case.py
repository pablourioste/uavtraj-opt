"""Writes the canyon run: an illustrative fast jet between two rows of no-fly walls.

    python utils/make_canyon_case.py      # data/cases/canyon_run.json

The jet is a point mass with round numbers. It is not a model of any real aircraft."""

import json
from pathlib import Path

import numpy as np

LENGTH, HALF_WIDTH = 24000.0, 480.0  # m


def centreline(x):
    return 1250 * np.sin(2 * np.pi * x / 11000) * np.sin(np.pi * np.clip(x / LENGTH, 0, 1)) ** 0.35


def main():
    data = Path(__file__).resolve().parents[1] / "data"
    jet = json.loads((data / "aircraft/generic_uav.json").read_text(encoding="utf-8"))
    jet.update(name="illustrative_jet", source="Round illustrative numbers for the canyon demo (point mass only). Not a model of any real aircraft.")
    jet["mass"] = {"m0_kg": 12000.0, "m_empty_kg": 8500.0, "fuel_max_kg": 3500.0}
    jet["geometry"] = {"S_m2": 28.0, "b_m": 10.0, "c_mac_m": 3.4}
    jet["inertia"] = {"Ixx": 13000.0, "Iyy": 75000.0, "Izz": 85000.0, "Ixz": 1300.0}
    jet["propulsion"] = {"P_max_W": 2.0e7, "eta_p": 0.8, "sfc_kg_per_kWh": 0.4, "thrust_z_offset_m": 0.0}
    jet["envelope"].update(V_ne=300.0, V_cruise=220.0, h_min_m=60.0, n_max=7.0, n_min=-2.0, phi_max_deg=78.0,
                           alpha_max_deg=20.0, theta_max_deg=40.0, theta_min_deg=-30.0)
    jet["aero"]["drag"] = {"CD0": 0.022, "k": 0.14}
    jet["aero"]["lift"].update(CL0=0.05, CLa=4.0)
    (data / "aircraft/illustrative_jet.json").write_text(json.dumps(jet, indent=2) + "\n", encoding="utf-8")

    walls, xs = [], np.linspace(1500, LENGTH - 1500, 22)
    for a, b in zip(xs[:-1], xs[1:]):
        for side, name in ((1, "R"), (-1, "L")):
            near = [[a, centreline(a) + side * HALF_WIDTH], [b, centreline(b) + side * HALF_WIDTH]]
            quad = near + [[b, side * 5000.0], [a, side * 5000.0]]
            quad = quad[::-1] if side > 0 else quad
            walls.append({"id": f"{name}{len(walls) // 2 + 1}", "polygon": [[round(float(u), 1), round(float(v), 1)] for u, v in quad],
                          "h_min_m": 0, "h_max_m": 1500, "margin_m": 40})
    case = json.loads((data / "cases/uc08_optimal_missions.json").read_text(encoding="utf-8"))
    case.update(aircraft="data/aircraft/illustrative_jet.json", output="output/canyon")
    case["pipeline"].update(alpha=0.0, stages="UF", nodes_uf=140,
                            planner={"cell_m": 100, "heading_bins": 72, "step_m": 260, "bank_fraction": 0.9, "safety_m": 30})
    case["missions"] = [{"id": "C-01", "title": "Canyon run", "h0_m": 300, "climb_m": 0, "V_mps": 220, "bank_deg": 74,
                         "start": [0, 0], "start_heading_deg": 0, "end": [LENGTH, 0], "end_heading_deg": 0, "nfz": walls}]
    (data / "cases/canyon_run.json").write_text(json.dumps(case, indent=1) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
