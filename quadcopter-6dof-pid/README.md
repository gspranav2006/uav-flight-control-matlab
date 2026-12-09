# 6-DOF Quadcopter Simulation with Cascaded PID

Simulink simulation of a 12-state 6-DOF quadcopter using cascaded outer-inner PID loops and a rate-limited waypoint generator under wind noise.

## Model Details

- **Plant (`quad_dynamics`)**: 12 states `[x, y, z, phi, theta, psi, xdot, ydot, zdot, p, q, r]` with `+`-configuration rotor thrust/torque equations, wind force inputs (`F_wind_x`, `F_wind_y`), and `theta` clamped inside `[-1.55, 1.55] rad` to avoid gimbal lock division by zero.
- **Control Mixing (`control_mixer`)**: Solves the 4x4 allocation matrix for motor speeds squared and clamps negative values to 0.
- **Cascaded PID Controller**:
  - X and Y outer loop: `P = 3, I = 0.1, D = 4` (output clamped to `[-4.5, 4.5]`, mapped through `1/g` and `-1/g` to desired roll and pitch).
  - Altitude loop: `P = 5, I = 0.5, D = 3` plus `m*g` gravity offset, clamped to `[-9.81, 15]` so net thrust never goes negative.
  - Roll, Pitch, and Yaw inner loop: `P = 5, I = 1, D = 2` (clamped to `[-2, 2]`).
  - Back-calculation anti-windup is enabled on all six PID blocks.
- **Trajectory Generator**: Smooths step target coordinates (default `[97, 33, 77] m`) using velocity limits `[1.5, 1.5, 1.0] m/s` and acceleration limits `[1.0, 1.0, 0.8] m/s^2`.
- **Wind Disturbance**: Band-limited white noise (`Cov = 0.1`, `Ts = 0.1 s`) applied along X and Y.

## Files

- `quadcopter_pid.slx` - Closed-loop Simulink model (`PreLoadFcn` runs `Constants.m` automatically on load).
- `Constants.m` - Mass, gravity, arm length, inertias, `kf`, and `km`.
- `run_pid_sim.m` - Runs `quadcopter_pid.slx` (`100 s`, `dt = 0.001 s`), prints position tracking stats, and saves `figures/pid_tracking_response.png`.

## How to Run

Open MATLAB in `quadcopter-6dof-pid/` and run:
```matlab
run('run_pid_sim.m')
```

Sample output (`T = 100 s`, target `[97, 33, 77] m`):
- Final position: `[97.41, 33.06, 76.99] m`
- Max axis overshoot: `1.42 %`
- Steady-state error (`t >= 85 s`): `0.55 m` RMSE

![PID tracking response](figures/pid_tracking_response.png)
