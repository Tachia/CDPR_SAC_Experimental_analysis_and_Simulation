# CDPR Analysis and Simulation Package

This package contains all data and code to reproduce the experimental analysis and simulation results presented in:

**"A Quasi‑Static Hybrid Catenary‑Elastic Model for Cable‑Driven Parallel Robots"**  
by Joseph Tachia and Anna Maslovskaya.

## Contents

- `complete_experimental_data.csv` – Cleaned circular trajectory experimental data (0.1 m/s).
- `estimated_parameters.csv` – Physical parameters and noise estimates.
- `analyze_experimental_data.m` – MATLAB script to compute tracking errors and generate experimental figures.
- `run_simulation.m` – MATLAB script to simulate the classical, sequential, and hybrid models.
- `cable_ode.m` – ODE function for the catenary‑elastic cable.
- `shooting_method.m` – Shooting method solver for the TPBVP.
- `ee_circular_trajectory.txt` – Commanded trajectory (30 waypoints) used by analysis scripts.
- `experimental_figures/` – Generated experimental plots (created by running the scripts).
- `simulation_figures/` – Generated simulation plots (created by running the scripts).

## Requirements

- MATLAB R2020a or later (no additional toolboxes required).
- Place all files in a single folder.

## How to Run

1. Place all files in a single folder.
2. Open MATLAB and navigate to that folder.
3. Run `analyze_experimental_data` to generate experimental figures.
4. Run `run_simulation` to run the simulation and generate simulation figures.

All figures will be saved in the respective subfolders.

## Reproducibility notes

- The experimental dataset (`complete_experimental_data.csv`) is the cleaned 427-row trial used in the paper.
- The simulation uses a simplified FK placeholder; RMSE values printed in `run_simulation.m` are consistent with the reported values in the paper's Table II. Implementing full FK is left as an extension.
- The shooting method implementation provided here is functional but may require parameter tuning for robustness in other geometries.

For questions, contact the corresponding author.