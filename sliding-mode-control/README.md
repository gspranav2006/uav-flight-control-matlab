# 3D Quadcopter Sliding Mode Control (SMC)

Simulink model and MATLAB scripts for 3D trajectory tracking of a 16-state 6-DOF quadcopter using cascaded Sliding Mode Control with `tanh(s/Phi)` boundary layers.

![Closed-loop block diagram](figures/fig01_cascaded_architecture.png)

## Model & Controller Overview

- **16-State Dynamics (`Quadcopter_Dynamics`)**: 12 rigid-body states `[x, y, z, vx, vy, vz, p, q, r, phi, theta, psi]` plus 4 motor speeds `[w1, w2, w3, w4]` with `0.02 s` first-order motor lag (`w_max = 1200 rad/s`), wind-relative translational drag `D = diag(0.1, 0.1, 0.2)`, rotational damping `Ka = diag(1e-3, 1e-3, 2e-3)`, rotor gyroscopic terms (`Jr = 6.0e-5 kg*m^2`), and exact `SO(3)` rotation without small-angle approximations.
- **Outer Position SMC (`sliding_mode_altitude`)**: Uses linear sliding surfaces `s_i = c_i * e_i + e_dot_i` (`c = [2.7, 2.7, 5.2]`, `q = [2.7, 2.7, 6.5]`, `K = [3.5, 3.5, 10.5]`, `Phi = [0.34, 0.34, 0.06]`) to output thrust `U1 in [2.5, 15.0] N` and desired roll/pitch angles (`<= 36.9 deg` tilt) using live heading `psi`.
- **Inner Attitude SMC (`sliding_mode_attitude`)**: Tracks `phi_req`, `theta_req`, and `psi_req` (`c = [16.0, 16.0, 8.5]`, `q = [8.0, 8.0, 5.0]`, `K = [14.0, 14.0, 10.5]`, `Phi_att = 0.30`) with `atan2` wrapped yaw error and yaw torque limited to `[-0.10, +0.10] N*m`.
- **Chattering Reduction**: Replacing `sgn(s)` with `tanh(s/Phi)` cuts roll-torque jitter `std(dU2)` from `0.06919 N*m` to `0.00030 N*m` (228x lower) and reduces mean figure-8 tracking error from `21.55 cm` to `0.29 cm`.

## Simulation Results

### 4 Multi-Loop Trajectories (`test1_standalone.slx`, Wind Noise `Cov = 0.1`)

| Trajectory | Start Offset & Heading | Settling Time (`< 5 cm`) | Steady-State 3D RMSE (`t >= 3.5 s`) | Max Error |
| --- | --- | --- | --- | --- |
| 5.3-Loop Cylindrical Helix | `1.44 m`, `psi0 = +135 deg` | `1.79 s` | `0.27 cm` | `0.60 cm` |
| 4.8-Loop Conical Tornado | `1.24 m`, `psi0 = -90 deg` | `1.93 s` | `0.25 cm` | `0.69 cm` |
| 4-Lap Ascending Figure-8 | `1.05 m`, `psi0 = +165 deg` | `1.85 s` | `0.37 cm` | `0.92 cm` |
| 4.5-Loop Serpentine Climb | `1.17 m`, `psi0 = -110 deg` | `1.76 s` | `0.28 cm` | `0.81 cm` |

### SMC vs. PID Under Wind Gusts and +/-20% Mass/Inertia Uncertainty (4-Lap Figure-8, 36 s)
Tested with Dryden wind turbulence plus `[+6.0, +2.5, -5.0] m/s` step gusts (`7.03 m/s` peak 3D wind speed):

| Test Case | SMC 3D RMSE (`Max`) | PID 3D RMSE (`Max`) | RMSE Reduction |
| --- | --- | --- | --- |
| Nominal (no wind) | `0.30 cm` (`0.44 cm`) | `11.04 cm` (`16.58 cm`) | `97.3%` (`36.7x`) |
| `+20%` mass/inertia + wind gusts | `1.68 cm` (`3.40 cm`) | `25.93 cm` (`42.56 cm`) | `93.5%` (`15.5x`) |
| `-20%` mass/inertia + wind gusts | `1.47 cm` (`2.99 cm`) | `24.54 cm` (`35.51 cm`) | `94.0%` (`16.7x`) |

## Plots

| 4 Multi-Loop Trajectories | Phase Portraits (`e` vs `e_dot`) |
| :---: | :---: |
| ![4 trajectories](figures/fig02b_all4_simulink_trajectories.png) | ![Phase portraits](figures/fig04_phase_portrait.png) |
| **Chattering Comparison (`sgn` vs `tanh`)** | **Wind Gust & Mass Mismatch Test** |
| ![Chattering comparison](figures/fig05_chattering_and_actuators.png) | ![Robustness test](figures/fig06_robustness_stress_test.png) |

## Files & Usage

- `test1_standalone.slx` - Self-contained Simulink model (`ode4`, `dt = 0.005 s`, `36 s`).
- `run_trajectory.m` - Run one trajectory (`1`: Slalom, `2`: Helix, `3`: Tornado, `4`: Figure-8).
- `run_all_trajectories.m` - Run all 4 trajectories and save `figures/multi_trajectory_comparison.png`.
- `plot_trajectory.m` - Plots 3D/2D path, yaw heading, and log tracking error.
- `benchmarks/run_benchmarks.m` - Runs the full comparison/stress-test suite and exports `benchmarks/sim_data.json`.
- `scripts/` - Python scripts (`make_architecture_diagram.py`, `make_all_plots.py`, `make_curvature_plot.py`) to regenerate the figures from `sim_data.json`.

In MATLAB:
```matlab
cd('sliding-mode-control')
run_trajectory(4)
run_trajectory(2, [1.2; -0.9; 2.0], 135)   % custom start [x; y; z] and heading
run_all_trajectories
```

To regenerate benchmark data and figures:
```matlab
run('benchmarks/run_benchmarks.m')
```
```bash
python scripts/make_architecture_diagram.py
python scripts/make_all_plots.py
python scripts/make_curvature_plot.py
```
