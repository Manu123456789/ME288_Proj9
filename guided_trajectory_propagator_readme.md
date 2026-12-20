# 3-DOF ECI Trajectory Propagator with Predictive Proportional Navigation (PPN)
## Architecture Blueprint & High-Fidelity Calibration Playbook

This document is a complete technical reference for extending a validated 6-state Earth-Centered Inertial (ECI) ballistic trajectory propagator into a **3-DOF guided interceptor + $\beta$-target engagement simulation** using **Predictive Proportional Navigation (PPN / Zero-Effort Miss)**, and systematically fine-tuning it to match a high-fidelity (6-DOF) reference simulation.

---

## 1. Core Philosophy & Scope

* **3-DOF Surrogate Approach:** Rather than modeling rotational equations of motion, inertia tensors, or aerodynamic moment tables, the 3-DOF model applies **capped, lagged lateral/divert acceleration directly** to a point mass in ECI. Angle of attack $\alpha$ is only needed to model the **energy bleed (induced drag)** of a turn, not to propagate body attitude.
* **Pure ECI Dynamics:** All equations of motion integrate in ECI so Newton's second law applies without Coriolis or centrifugal pseudo-forces. Any Earth-fixed (ECEF) sensor updates are converted strictly at the outer update boundary.
* **Reuse Existing Physics:** Your existing `Gravity.m`, `Atmos.m`, `Altitude.m`, and table-based `Drag.m` remain separate, untouched files called through clean wrappers. The target reuses the exact same gravity and atmosphere models, replacing the aerodynamic tables with a supplied ballistic coefficient $\beta_T$.

---

## 2. System Architecture

The simulation is organized into **three clean layers** so that discrete sensor updates, predictive rollouts, and adaptive numerical integration never conflict:

```text
+===========================================================================+
| LAYER 1: OUTER PERIODIC UPDATE LOOP (Discrete Sensor / Track Cadence)     |
|  - Ingests periodic updates at t_k: (R_T, V_T, beta_T) and optional       |
|    interceptor nav re-seed (R_I, V_I)                                     |
|  - Converts ECEF -> ECI (with omega_E x R_ECI transport velocity)         |
|  - Spawns un-guided ballistic shadow branch from each update for plotting |
+===================================+=======================================+
                                    |  Window [t_k, t_{k+1}]
                                    v
+===========================================================================+
| LAYER 2: DISCRETE PPN GUIDANCE LOOP (Fixed Guidance Rate, e.g., 1-10 Hz)  |
|  - Runs fast Zero-Effort Rollout (fixed-step RK4) of:                     |
|      (a) Target using beta_T                                              |
|      (b) Interceptor ballistically (zero maneuver accel)                  |
|  - Finds predicted Closest Point of Approach (CPA) -> t_go                |
|  - Computes Zero-Effort Miss: ZEM = R_T_pred(t+t_go) - R_I_bal(t+t_go)    |
|  - Computes a_cmd = (N / t_go^2) * ZEM_perp                               |
+===================================+=======================================+
                                    |  Held a_cmd over [t_g, t_g + dt_g]
                                    v
+===========================================================================+
| LAYER 3: INNER ADAPTIVE PROPAGATOR (MATLAB ode45, Stacked 13-16 States)   |
|  - Integrates Interceptor [R_I; V_I; m_I; (a_act)] + Target [R_T; V_T]    |
|  - Steering/Actuator applies a_max(q), orthogonality, lag tau, fuel burn  |
|  - Coupled Drag applies live S_ref/m(t), induced drag, & power-on credit  |
|  - ode45 Events cleanly halt on CPA, fuel burnout (m <= m_dry), or impact |
+===========================================================================+
```

> **Critical Implementation Rule — Never Nest `ode45` Inside `ode45`:**
> Do **not** call `ode45` for the PPN zero-effort rollout *inside* the main `ode45` derivative function. Nested adaptive solvers will crawl and can trigger step-size thrashing. Instead, step the main `ode45` across discrete guidance intervals `[t_g, t_g + dt_g]` (e.g., `dt_g = 0.1 s` to `1.0 s`), run a fast **fixed-step RK4** predictor at the start of each guidance tick, and hold `a_cmd` constant (or pass it through the first-order lag state) across that guidance interval.

---

## 3. Mathematical Formulation

### 3.1 State Vector
Stack both vehicles into a single state vector so both advance synchronously in ECI:

* **Baseline 13-State Vector (Instantaneous Actuator):**
  $$\mathbf{y} = \begin{bmatrix} \mathbf{R}_I \\ \mathbf{V}_I \\ m_I \\ \mathbf{R}_T \\ \mathbf{V}_T \end{bmatrix} \in \mathbb{R}^{13}$$
* **16-State Vector (3-DOF + First-Order Autopilot Lag $\tau$):**
  Augment $\mathbf{y}$ with the 3-element achieved maneuver acceleration $\mathbf{a}_{\text{act}} \in \mathbb{R}^3$ to model airframe pitch/fin/valve response without 6-DOF rotational states:
  $$\dot{\mathbf{a}}_{\text{act}} = \frac{1}{\tau}\left(\mathbf{a}_{\text{cmd,sat}} - \mathbf{a}_{\text{act}}\right)$$

### 3.2 Equations of Motion (ECI)
* **Interceptor Kinematics & Dynamics:**
  $$\dot{\mathbf{R}}_I = \mathbf{V}_I$$
  $$\dot{\mathbf{V}}_I = \mathbf{a}_{\text{grav}}(\mathbf{R}_I) + \mathbf{a}_{\text{drag}}(\mathbf{R}_I, \mathbf{V}_I, m_I, \text{throttle}, C_L) + \mathbf{a}_{\text{aero}} + \mathbf{a}_{\text{thr}}$$
  $$\dot{m}_I = -\frac{\|\mathbf{T}\|}{I_{sp}\, g_0} = -\frac{m_I \|\mathbf{a}_{\text{thr}}\|}{I_{sp}\, g_0}$$
* **Target Kinematics & Dynamics ($\beta$-Model):**
  $$\dot{\mathbf{R}}_T = \mathbf{V}_T$$
  $$\dot{\mathbf{V}}_T = \mathbf{a}_{\text{grav}}(\mathbf{R}_T) - \frac{q_T}{\beta_T}\frac{\mathbf{V}_{\text{rel},T}}{U_T}$$
  where $\mathbf{V}_{\text{rel}} = \mathbf{V} - \boldsymbol{\omega}_E \times \mathbf{R}$, $U = \|\mathbf{V}_{\text{rel}}\|$, and $q = \frac{1}{2}\rho(H) U^2$.

> **Target $\beta_T$ Unit Convention:**
> This equation requires **mass-based** ballistic coefficient $\beta_T = \dfrac{m_T}{C_{D,T} S_{\text{ref},T}}$ in $\text{kg/m}^2$ (matching `1 / inverseBeta` in `Drag.m`). If your external updates supply **weight-based** $\beta_T$ in $\text{N/m}^2$ (or $\text{lb/ft}^2$), divide by $g_0 = 9.80665\;\text{m/s}^2$ (after converting to SI) on ingest.

### 3.3 Predictive Proportional Navigation (PPN / ZEM)
At each guidance tick $t$:
1. **Zero-Effort Rollout:** Starting from current $(\mathbf{R}_I, \mathbf{V}_I, m_I)$ and $(\mathbf{R}_T, \mathbf{V}_T)$, propagate both forward with a fast fixed-step RK4 (e.g., $\Delta t_{\text{pred}} = 0.2\text{--}0.5\text{ s}$) with **zero maneuver acceleration** until range rate $\mathbf{r}_{\text{pred}} \cdot \mathbf{v}_{\text{pred}}$ crosses from negative (closing) to positive (opening). Refine the exact crossing time via linear interpolation to obtain predicted time-to-go $t_{go}$.
2. **Zero-Effort Miss ($\mathbf{ZEM}$):**
   $$\mathbf{ZEM}(t) = \mathbf{R}_{T,\text{pred}}(t + t_{go}) - \mathbf{R}_{I,\text{bal}}(t + t_{go})$$
3. **Guidance Command:**
   $$\mathbf{a}_{\text{cmd}} = \frac{N}{t_{go}^2}\,\mathbf{ZEM}_{\perp}$$
   * **Projection:** For lateral-only (aero or perpendicular divert) steering, project $\mathbf{ZEM}$ perpendicular to the line-of-sight unit vector $\hat{\mathbf{r}}$ (or $\hat{\mathbf{V}}_{\text{rel}}$):
     $$\mathbf{ZEM}_{\perp} = \mathbf{ZEM} - (\mathbf{ZEM} \cdot \hat{\mathbf{r}})\hat{\mathbf{r}}$$
     If axial thruster divert is permitted, use full 3D $\mathbf{ZEM}$.
   * **Terminal Singularity Guard:** Because $1/t_{go}^2 \to \infty$ as $t_{go} \to 0$, freeze or zero $\mathbf{a}_{\text{cmd}}$ once $t_{go} < t_{go,\min}$ (typically $0.1\text{--}0.5\text{ s}$).

### 3.4 Decoupled Steering, Dynamic Pressure ($q$), & Drag Coupling
Keep **Guidance** (computes ideal $\mathbf{a}_{\text{cmd}}$) strictly separate from **Steering/Actuation** (enforces physical limits):

1. **Aerodynamic Steering (High-$q$ Regime):**
   * Lift must be orthogonal to air-relative velocity: $\mathbf{a}_{\perp} = \mathbf{a}_{\text{cmd}} - (\mathbf{a}_{\text{cmd}} \cdot \hat{\mathbf{V}}_{\text{rel}})\hat{\mathbf{V}}_{\text{rel}}$.
   * Cap magnitude by dynamic-pressure authority and structural load limit:
     $$a_{\text{aero,max}}(q) = \min\!\left(q \frac{S_{\text{ref}}}{m_I} C_{L,\max},\; n_{\max} g_0\right)$$
   * Burns zero propellant.
2. **Thruster Divert (Low-$q$ / Residual Command):**
   * Covers any residual command $\mathbf{a}_{\text{rem}} = \mathbf{a}_{\text{cmd}} - \mathbf{a}_{\text{aero}}$ (or the entire command if `allowAeroSteer = false`).
   * Capped by $a_{\text{thr,max}} = T_{\max} / m_I$ while $m_I > m_{\text{dry}}$; sets `throttle` $\in [0, 1]$ and mass flow $\dot{m}_I$.
3. **Coupled Drag & Energy Bleed:**
   * **Live $S_{\text{ref}}/m(t)$:** Do **not** use a cached constant `K_norm = S_ref / m0`. Pass live `m_I(t)` into the drag wrapper so drag acceleration rises accurately as propellant burns.
   * **Power-On Base-Drag Reduction:** When an aft thruster fires, scale axial/total drag by $(1 - \text{throttle} \cdot f_{\text{base}})$ or query a dedicated `CA_on_table`.
   * **Maneuver-Induced Drag (Two Options):**
     * *Option A (Table Inversion — Physics-Based):* Compute $C_{L,\text{req}} = \frac{m_I \|\mathbf{a}_{\text{aero}}\|}{q S_{\text{ref}}}$, invert your $(M, \alpha) \to C_L$ table to find $\alpha_{\text{man}}(t)$, and evaluate `Drag` at $\alpha_{\text{man}}(t)$.
     * *Option B (Empirical Drag Polar — Fast Output-Matching):* Keep your baseline ballistic $C_D$ and add $\Delta C_D = k\, C_{L,\text{req}}^2$, tuning $k$ against the high-fi velocity curve.

### 3.5 Frame Conversion (`ecef2eci`)
When external updates arrive in ECEF, convert once at the update boundary using WGS-84 Earth rate $\boldsymbol{\omega}_E = [0,\; 0,\; 7.292115\times 10^{-5}]^T\;\text{rad/s}$:
$$\mathbf{R}_{\text{ECI}} = \mathbf{C}_z(\omega_E t)\,\mathbf{R}_{\text{ECEF}}, \qquad \mathbf{V}_{\text{ECI}} = \mathbf{C}_z(\omega_E t)\,\mathbf{V}_{\text{ECEF}} + \boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$$
*(Omitting $\boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$ introduces up to $\sim 465\text{ m/s}$ velocity error near the equator.)*

---

## 4. Integrating with Your Existing Propagator Codebase

Keep your existing `Gravity.m`, `Atmos.m`, and `Drag.m` untouched on the MATLAB path and connect them via function handles:

```matlab
opts.gravityFcn = @(R, o) Gravity(R);
opts.atmosFcn   = @(H) Atmos(H);
opts.dragFcn    = @(R, V, m, t, throttle, CL_used, o) ...
    wrapExistingDrag(R, V, m, t, throttle, CL_used, o);

function [a_drag, CD_eff] = wrapExistingDrag(R, V, m, t, throttle, CL_used, o)
    [~, aero] = Drag(R, V, t); % Calls your existing table-based Drag.m
    if isempty(aero)
        a_drag = zeros(3, 1); CD_eff = 0; return;
    end
    CD_eff = max(0.05, aero.CD * (1 - throttle * o.powerOnDragFrac) + o.k_induced * CL_used^2);
    V_rel  = V - cross(o.omegaE, R);
    a_drag = -aero.qbar * (o.S_ref / m) * CD_eff * (V_rel / norm(V_rel));
end
```

### Numerical Best Practices for `ode45`
* **Tolerances:** Never use MATLAB's default `RelTol = 1e-3` in ECI (it allows $\sim 6.4\text{ km}$ step error at Earth radius). Use `RelTol = 1e-9` and a state-scaled `AbsTol` vector (`1e-3` m for positions, `1e-4` m/s for velocities, `1e-4` kg for mass), with `MaxStep = 0.25` s.
* **Use `Events` for Discontinuities:** Monitor CPA ($\mathbf{r}\cdot\mathbf{v} = 0$, rising), propellant burnout ($m_I - m_{\text{dry}} = 0$, falling), and ground impact ($H = 0$, falling) via `odeset('Events', ...)`. On burnout, stop cleanly, set `fuelEmpty = true`, clamp $m_I = m_{\text{dry}}$, and restart the remaining coast segment.
* **Post-Pass Telemetry:** Never log accelerations inside the `odefun` callback (rejected trial probes will corrupt the log). Re-evaluate accelerations in a clean post-pass loop over only the accepted output rows.

---

## 5. High-Fidelity to 3-DOF Calibration & Fine-Tuning Playbook

### 5.1 Ideal Baseline Flight Export Checklist
Export **one full maneuvering baseline flight** from your high-fidelity sim as a time-aligned `.mat` struct in **SI units and ECI**, sampled at 20–50 Hz:

* **Tier 1 (Must-Have):** `t`, `R_I`, `V_I`, `A_I_nongrav` (specific force $\mathbf{a}_{\text{tot}} - \mathbf{a}_{\text{grav}}$ in ECI), `m_I`, `R_T`, `V_T`, `thruster_on` / `T_mag` (or `T_vec_ECI`).
* **Tier 2 (High-Leverage — Removes Guesswork):** Force breakdown (`A_drag_ECI`, `A_lift_ECI`, `A_thrust_ECI`), aero/atmos states (`qbar`, `Mach`, `rho`, `alpha_deg`, `beta_deg`), guidance internals (`a_cmd_ECI`, `t_go`, `ZEM_ECI`), and the exact periodic update log (`t_upd`, `R_T_upd`, `V_T_upd`, `beta_T_upd`, `R_I_upd`, `V_I_upd`).
* **Header Metadata:** `m0`, `m_dry`, `S_ref`, target `beta_T` (with explicit units), Earth constants ($\mu, R_E, J_2, \omega_E$), and phase timestamps (boost burnout, guidance enable, terminal handoff).

### 5.2 Five-Step Calibration Workflow

| Step | Goal | Procedure | What to Extract / Verify |
| :--- | :--- | :--- | :--- |
| **1. Environment Check** | Eliminate baseline drift | Evaluate your `Gravity`, `Atmos`, and `omegaE` along the hi-fi `R_I(t), V_I(t)` states. | Confirm `rho`, `Mach`, `qbar`, and `a_grav` match hi-fi within $<1\%$. Verify $\omega_E = 7.292115\times 10^{-5}$ rad/s. |
| **2. Open-Loop Replay** | Isolate physics from guidance | Feed the recorded hi-fi lateral maneuver acceleration $\mathbf{a}_{\text{man,HiFi}}(t)$ directly into your ballistic propagator (guidance OFF). | Path shape should match closely. Remaining speed/arrival-time error directly measures missing **energy bleed** (induced drag / plume effects). |
| **3. Drag & Energy-Bleed Fit** | Match speed & energy history | Compare your `Drag` axial deceleration against hi-fi axial deceleration during coast, high-$\alpha$ turns, and thruster burns. | Tune `k_induced` (or verify $C_L \to \alpha_{\text{man}}$ table inversion) and `powerOnDragFrac` until 3-DOF velocity tracks hi-fi. |
| **4. Actuator Envelope Fit** | Match turning authority & response | Plot hi-fi achieved lateral $g$'s vs. `qbar` and compare achieved lateral accel against `a_cmd_ECI`. | Fit acceleration ceiling $a_{\max}(q)$ (or $C_{L,\max}$ & $T_{\max}$), structural cap $n_{\max}$, effective $I_{sp}$ from $\dot{m}$, and first-order lag $\tau$. |
| **5. Closed-Loop PPN Tune & Validate** | Match macro trajectory & miss | Enable PPN/ZEM with the fitted actuator and replay the exact update log. Tune $N$, `dt_g`, and $t_{go,\min}$ on calibration cases, then test on **2–3 blind hi-fi runs**. | Validate macro 3D trajectory, speed profile, intercept time, propellant used, and miss distance. |

---

## 6. Verification Plots & Success Criteria

A 3-DOF surrogate is not meant to replicate millisecond 6-DOF body oscillations; it is verified when it matches the **macro trajectory, energy/speed history, propellant budget, and intercept timing**. Always inspect two diagnostic views:

1. **3D ECI Ballistic-vs-Guided View:** Overlay the truth hi-fi track, the 3-DOF guided track, the $\beta$-propagated target, and the **dashed ballistic shadow branches** spawned from each update (clipped to $t_{\text{final}}$) to confirm each update and maneuver bends the trajectory in the right direction.
2. **2×2 GNC Telemetry Dashboard:**
   * *Range & Closing Speed $V_c$* (verify smooth CPA).
   * *Commanded vs. Achieved Aero & Thruster Accel* (verify $q$-handoff and saturation).
   * *Dynamic Pressure $q$ & Mass $m_I$* (verify fuel stays above $m_{\text{dry}}$ or halts cleanly on burnout).
   * *Power-Off vs. Actual Drag & $|\boldsymbol{\Omega}_{\text{LOS}}|$* (verify drag coupling and LOS rate nulling).