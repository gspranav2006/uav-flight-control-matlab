# Quadcopter Control (MATLAB / Simulink)

Simulink models and MATLAB scripts for 6-DOF quadcopter control using cascaded PID and 3D Sliding Mode Control (SMC).

- `quadcopter-6dof-pid/` - 12-state quadcopter model with cascaded PID loops and wind noise.
- `sliding-mode-control/` - 16-state quadcopter model with 3D sliding mode control (`tanh` boundary layer) and multi-loop trajectory tracking.

## How to run

For PID:
```matlab
cd('quadcopter-6dof-pid')
run('run_pid_sim.m')
```

For SMC:
```matlab
cd('sliding-mode-control')
run_trajectory(4)
run_all_trajectories
```
