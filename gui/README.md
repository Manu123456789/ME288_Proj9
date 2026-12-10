# ECI Windowed Guided Trajectory Propagator Package

Self-contained MATLAB demonstrator extending the 6-state windowed ECI `propagate_traj` framework to a 13-state coupled interceptor + ballistic-coefficient target engagement.

## Contents

- `propagate_traj.m` — 6-state ECI ballistic propagator (`[R, V, time, acc_grav, acc_drag] = propagate_traj(R0, V0, tStart, tStop, dt, opts)`). Supports both interceptor drag and `opts.beta` target drag.
- `propagate_guided_window.m` — 13-state ECI guided window propagator (`[R_I; V_I; m_I; R_T; V_T]`) with decoupled 3D True/Augmented Proportional Navigation, dynamic-pressure-dependent aero/thruster steering, power-on base-drag reduction, and `ode45` `Events` for CPA and fuel burnout.
- `ecef2eci.m` — Standalone ECEF-to-ECI position and velocity converter (includes the `omega_E x R_ECI` transport velocity term using WGS-84 `7.292115e-5 rad/s`).
- `run_engagement_demo.m` — Main demonstrator script that synthesizes periodic updates, runs the windowed engagement loop, spawns ballistic shadow tracks at each update, and calls the plotting script.
- `plot_engagement_eci.m` — Pure-ECI 3D ballistic-vs-guided comparison plot and 2x2 GNC telemetry dashboard.

## Quick Start

1. Extract this folder and set it as your current folder in MATLAB.
2. Run:
   ```matlab
   run_engagement_demo
   ```

## Integrating Existing Physics Models

Override the function handles on `opts` inside `run_engagement_demo.m` without editing the propagators:

```matlab
opts.gravityFcn = @(R, o) Gravity(R);
opts.atmosFcn   = @(H) Atmos(H);
opts.dragFcn    = @(R, V, m, t, throttle, CL_used, o) ...
    wrapTableDrag(R, V, m, t, throttle, o);
```
