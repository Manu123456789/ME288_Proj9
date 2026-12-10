# 3-DOF ECI Guided Trajectory Propagator

A modular MATLAB package for propagating a guided 3-DOF interceptor and a ballistic-coefficient ($\beta$) target in **Earth-Centered Inertial (ECI)** coordinates. It builds directly on the windowed `propagate_traj` architecture, keeping periodic updates and frame conversions in an outer loop while `ode45` integrates smooth coupled dynamics inside each window.

---

## 1. Quick Start

1. Place all package files in your working MATLAB directory (alongside your existing `Drag.m`, `Gravity.m`, and `Atmos.m` if calling them directly).
2. Run the standalone demonstrator:
   ```matlab
   run_engagement_demo
   ```
3. Inspect the two generated figures:
   - **Figure 1 (3D ECI View):** Guided interceptor, propagated target, update epochs, and dashed ballistic "what-if" shadow tracks spawned from each update.
   - **Figure 2 (2×2 GNC Dashboard):** Range & closing speed, aero vs. thruster steering split, dynamic pressure $q$ & fuel burn, and power-off vs. power-on drag alongside LOS rate nulling.

---

## 2. File Map

| File | Role | Responsibility |
| :--- | :--- | :--- |
| `run_engagement_demo.m` | **Conductor** | Configures parameters, loops over update windows, spawns ballistic shadow tracks, stitches histories, and launches plots. |
| `propagate_traj.m` | **6-State Ballistic Engine** | Baseline ECI window propagator (`[R, V, time, acc_grav, acc_drag]`). Passing `opts.beta` switches it from interceptor drag to target $\beta$-drag, allowing one file to propagate both the target and ballistic shadow branches. |
| `propagate_guided_window.m` | **13-State Guided Engine** | Windowed guided counterpart to `propagate_traj`. Advances the interceptor (with mass) and target simultaneously in a single `ode45` call. |
| `ecef2eci.m` | **Frame Boundary** | Standalone ECEF-to-ECI converter (including the $\boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$ velocity transport term). Kept outside the propagators so all dynamics remain strictly ECI. |
| `plot_engagement_eci.m` | **Visualizer** | Generates the pure-ECI 3D ballistic-vs-guided comparison plot and 2×2 GNC telemetry dashboard from the stitched `sim` struct. |

---

## 3. Architecture: Outer Loop vs. Inner Loop

### Outer Update Loop (`run_engagement_demo.m`)
The outer loop steps from one periodic update timestamp $t_k$ to the next:

1. **Frame Conversion & Re-seeding:** If an incoming update is flagged `'ECEF'`, `ecef2eci` converts it once at the window boundary; `'ECI'` updates pass straight through. The target state $(\mathbf{R}_T, \mathbf{V}_T)$ and $\beta_T$ are updated. When `hasObjUpdate` is `true`, the interceptor's $(\mathbf{R}_I, \mathbf{V}_I)$ are also re-seeded while keeping tracked mass $m_I$ continuous.
2. **Ballistic Shadow Branch:** Before running the guided window, `propagate_traj` is called from the interceptor's current state through `t_end`. This generates the dashed reference track showing where the vehicle would fly ballistically from that update onward.
3. **Guided Window & Stitching:** `propagate_guided_window` integrates `[tStart, tStop]`. Its outputs are stitched onto the master `sim` history (dropping the duplicate boundary row unless an intentional interceptor reset occurred), and the final state carries into the next window until intercept or `t_end`.

### Inner Physics Loop (`propagate_guided_window.m`)
Both vehicles are stacked into a single **13-state vector** inside one `ode45` call:

$$\mathbf{y} = \begin{bmatrix} \mathbf{R}_I & \mathbf{V}_I & m_I & \mathbf{R}_T & \mathbf{V}_T \end{bmatrix}^T$$

Because both vehicles share the same integrator, every trial probe sees exact, time-synchronized interceptor and target states with zero interpolation error. Each evaluation runs four clean stages:

1. **Baseline Physics:** Evaluates ECI gravity and co-rotating air data for both vehicles, target drag from $\beta_T$, and baseline power-off interceptor drag.
2. **Guidance (`pnGuidance`):** Pure geometry. Computes closing speed $V_c$ and line-of-sight rotation rate $\boldsymbol{\Omega}_{\text{LOS}}$, then outputs an ideal acceleration command $\mathbf{a}_{\text{cmd}}$ via 3D Proportional Navigation (with an optional Augmented PN feedforward term for atmospheric target deceleration).
3. **Steering & Actuation (`steerActuator`):** Enforces physical constraints on $\mathbf{a}_{\text{cmd}}$:
   - **High $q$ (endo-atmospheric):** Satisfies lateral commands with aerodynamic lift first (projected perpendicular to $\mathbf{V}_{\text{rel}}$, capped by $C_{L,\max}$ and structural $g$-limit, zero fuel burn).
   - **Low $q$ / Residual command:** Hands remaining authority to thrusters capped by $T_{\max}/m_I$, depleting mass at $\dot{m} = -\|\mathbf{T}\| / (I_{sp}\, g_0)$.
   - *(Set `opts.allowAeroSteer = false` for thruster-only steering.)*
4. **Coupled Drag:** Computes actual interceptor drag using live $S_{\text{ref}}/m(t)$, adding induced drag from aero turns and applying power-on base-drag reduction proportional to thruster throttle.

---

## 4. Key Design Choices

- **Clean `ode45` `Events`:** Closest Point of Approach ($\mathbf{r}\cdot\mathbf{v} = 0$, rising), propellant exhaustion ($m_I \le m_{\text{dry}}$), and ground impacts are handled via `odeset('Events', ...)` rather than mid-step `if` switches. If fuel runs dry mid-window, `ode45` halts cleanly at burnout and restarts a smooth coast.
- **Post-Pass Telemetry:** Accelerations (`acc_grav`, `acc_drag`, steering split, etc.) are evaluated in a clean post-pass on accepted output rows only, preventing rejected `ode45` trial probes from polluting logged histories.
- **WGS-84 Constants & Tolerances:** Uses $\omega_E = 7.292115\times 10^{-5}\;\text{rad/s}$, $GM = 3.986004418\times 10^{14}\;\text{m}^3/\text{s}^2$, `RelTol = 1e-9`, and state-scaled `AbsTol` so ECI position accuracy stays tight.

---

## 5. Calling Your Existing `Drag`, `Gravity`, and `Atmos` Files

You do **not** need to modify or replace your existing `Gravity.m`, `Atmos.m`, or `Drag.m` files. Keep them as separate files on your MATLAB path and point `opts` to them in `run_engagement_demo.m`:

```matlab
opts.gravityFcn = @(R, o) Gravity(R);
opts.atmosFcn   = @(H) Atmos(H);
opts.dragFcn    = @(R, V, m, t, throttle, CL_used, o) ...
    callExistingDrag(R, V, m, t, throttle, o);

function [a_drag, CD_eff] = callExistingDrag(R, V, m, t, throttle, o)
    [~, aero] = Drag(R, V, t); % Calls your existing table-based Drag.m
    if isempty(aero)
        a_drag = zeros(3, 1); CD_eff = 0; return;
    end
    CD_eff = aero.CD * (1 - throttle * o.powerOnDragFrac);
    V_rel  = V - cross(o.omegaE, R);
    a_drag = -aero.qbar * (o.S_ref / m) * CD_eff * (V_rel / norm(V_rel));
end
```

---

## 6. Target $\beta_T$ Convention

For the target, knowing its ballistic coefficient $\beta_T$ alongside its periodic position and velocity updates is all that is needed—it automatically reuses `opts.gravityFcn` and `opts.atmosFcn`.

- **Required units:** Mass-based $\beta_T = \dfrac{m_T}{C_{D,T} S_{\text{ref},T}}$ in $\text{kg/m}^2$, so target drag acceleration is:
  $$\mathbf{a}_{T,\text{drag}} = -\frac{q_T}{\beta_T}\frac{\mathbf{V}_{\text{rel},T}}{U_T}$$
- **Unit check:** If your external updates supply weight-based $\beta_T$ in $\text{N/m}^2$ (or $\text{lb/ft}^2$), convert to $\text{kg/m}^2$ (divide $\text{N/m}^2$ by $g_0 = 9.80665\;\text{m/s}^2$) when ingesting the update.