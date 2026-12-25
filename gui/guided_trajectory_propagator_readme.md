# 3-DOF ECI Trajectory Propagator with Predictive Proportional Navigation (PPN)
## Complete Architecture Blueprint & Multi-Flight High-Fidelity Calibration Specification

This document is a self-contained, implementation-grade architectural and mathematical specification for extending a validated 6-state Earth-Centered Inertial (ECI) ballistic trajectory propagator into a **nominal, deterministic 3-DOF guided interceptor + $\beta$-target engagement simulation** using **Predictive Proportional Navigation (PPN / Zero-Effort Miss)**, and systematically calibrating it against multiple high-fidelity (6-DOF) reference flights.

The guidance and homing-loop structure follows the deterministic foundations of Paul Zarchan’s *Tactical and Strategic Missile Guidance* (3rd Edition)—specifically **Zero-Effort Miss PN** (Ch. 2), **Single-Time-Constant Homing Loops** (Ch. 3), **Acceleration Saturation** (Ch. 6), **Time-Constant & Optimal Guidance Effects** (Ch. 8), **Tactical Drag/Energy Zones** (Ch. 11), **Nonlinear Ballistic Engagements** (Ch. 15), **Predictive & Pulsed Guidance** (Ch. 16), **Ballistic Target $\beta$-Models** (Ch. 17), and **$t_{go}$ Sensitivity / Discrete Sampling** (Appendix A). Stochastic noise analysis, fading-memory/Kalman filtering (Ch. 4, 5, 7, 9), and EKF ballistic-coefficient estimation (Ch. 18) are intentionally excluded because this surrogate models nominal, deterministic engagements driven by pre-supplied track updates.

---

## 1. Core Philosophy & Scope

* **3-DOF Point-Mass Surrogate:** Rather than modeling 6-DOF rotational dynamics, inertia tensors, fin deflections, or aerodynamic moment tables, the 3-DOF model applies **capped, lagged lateral/divert acceleration directly** to a point mass in ECI. Angle of attack $\alpha$ is not propagated as an attitude state; it is only inferred (via $C_L$ or an empirical drag polar) to capture the **maneuver-induced drag (energy bleed)** of aerodynamic turns.
* **Pure ECI Dynamics:** All equations of motion integrate in an Earth-Centered Inertial (ECI) frame using WGS-84 constants so Newton’s second law applies without Coriolis or centrifugal pseudo-forces. Any Earth-Centered Earth-Fixed (ECEF) updates are converted strictly at the outer update boundary.
* **Decoupled "What" vs. "How":** Guidance (Layer 2) computes the *ideal* acceleration command $\mathbf{a}_{\text{cmd}}$ purely from predicted intercept geometry; it has zero knowledge of fins, thrusters, mass, or dynamic pressure. Steering and actuation (Layer 3) enforce physical reality—dynamic-pressure lift ceilings, orthogonality, thruster divert limits, autopilot lag $\tau$, propellant depletion, and coupled drag.
* **Reuse Existing Physics:** Existing gravity, atmosphere, altitude, and table-based drag models remain separate, untouched modules connected via thin adapter interfaces. The target reuses the exact same gravity and atmosphere models, replacing aerodynamic tables with a supplied ballistic coefficient $\beta_T$.

---

## 2. System Architecture

The simulation is organized into **three nested layers separated by timescale** so that discrete sensor updates, predictive rollouts, and adaptive numerical integration never conflict:

```text
+===========================================================================+
| LAYER 1: OUTER PERIODIC UPDATE LOOP (Slow, Discrete: every few seconds)   |
|  - Walks chronologically through update epochs t_k (k = 1 ... K)          |
|  - Converts ECEF -> ECI once at t_k (with omega_E x R_ECI transport term) |
|  - Overwrites target state (R_T, V_T, beta_T) and optional interceptor    |
|    navigation re-seed (R_I, V_I) while keeping mass m_I & a_act continuous|
|  - Spawns un-guided 6-state ballistic shadow branch from each t_k         |
|  - Preserves unclipped per-window target segments starting on each update |
+===================================+=======================================+
                                    |  Window [t_k, t_{k+1}]
                                    v
+===========================================================================+
| LAYER 2: DISCRETE PPN GUIDANCE COMPUTER (Medium, Discrete: 1 - 10 Hz)     |
|  - Executes outside the adaptive solver at fixed ticks t_g = t_k + n*dt_g |
|  - Runs fast fixed-step RK4 joint 12-state Zero-Effort Rollout of:        |
|      (a) Target using beta_T                                              |
|      (b) Interceptor ballistically (power-off drag at current mass m_I)   |
|  - Detects predicted Closest Point of Approach (r_pred . v_pred = 0+)     |
|    and refines exact t_go with one fractional RK4 sub-step                |
|  - Computes Zero-Effort Miss: ZEM = R_T_pred(t+t_go) - R_I_bal(t+t_go)    |
|  - Projects ZEM -> ZEM_perp and outputs a_cmd = (N_ppn / t_go^2)*ZEM_perp |
|  - Applies terminal cutoff (a_cmd = 0 when t_go < tgo_min)                |
+===================================+=======================================+
                                    |  Held a_cmd over [t_g, t_g + dt_g]
                                    v
+===========================================================================+
| LAYER 3: CONTINUOUS ADAPTIVE PLANT (Fast, Adaptive RK45, 16 States)       |
|  - Integrates stacked ECI state: [R_I; V_I; m_I; a_act; R_T; V_T]         |
|  - Computes physical ceiling a_max(q) and saturates a_cmd -> a_cmd_sat    |
|  - Advances 1st-order autopilot lag: da_act/dt = (a_cmd_sat - a_act)/tau  |
|  - Allocates a_act -> aero lift (high q, zero fuel) + thruster (residual) |
|  - Evaluates coupled drag: live S_ref/m_I(t), induced drag, power-on base |
|  - Solver Events cleanly halt on CPA, burnout (m_I <= m_dry), or impact   |
|  - Post-pass evaluates clean telemetry on accepted output timestamps only |
+===========================================================================+
```

> **Critical Architectural Rule — Never Nest Adaptive Solvers:**
> Never execute an adaptive ODE solver (`ode45` / `solve_ivp`) for the PPN zero-effort rollout *inside* the main adaptive derivative callback. Nested adaptive solvers cause severe runtime degradation and step-size thrashing. Instead, step the Layer 3 adaptive integrator across discrete guidance intervals $[t_g,\, t_g + \Delta t_g]$ (e.g., $\Delta t_g = 0.1\text{--}0.25\text{ s}$, per Zarchan App. A *Sampling Experiments*), run a fast **fixed-step RK4** predictor at the start of each tick, and hold $\mathbf{a}_{\text{cmd}}$ constant across that tick while the continuous lag state $\mathbf{a}_{\text{act}}$ smooths the transition.

---

## 3. Mathematical Formulation

### 3.1 WGS-84 Reference Constants (SI Units)
All layers share a single authoritative constant set:
* Earth gravitational parameter: $\mu = 3.986004418 \times 10^{14}\;\text{m}^3/\text{s}^2$
* Earth equatorial radius: $R_E = 6{,}378{,}137.0\;\text{m}$
* Earth zonal harmonic: $J_2 = 1.08262668 \times 10^{-3}$
* Earth rotation vector (ECI): $\boldsymbol{\omega}_E = [0,\; 0,\; 7.292115 \times 10^{-5}]^T\;\text{rad/s}$
* Standard gravity (for $I_{sp}$ and $g$-load scaling): $g_0 = 9.80665\;\text{m/s}^2$

### 3.2 Stacked State Vector (16 States)
Stacking both vehicles into a single state vector guarantees exact time synchronization at every adaptive trial probe with zero target-interpolation error:

$$\mathbf{y} = \begin{bmatrix} \mathbf{R}_I \\ \mathbf{V}_I \\ m_I \\ \mathbf{a}_{\text{act}} \\ \mathbf{R}_T \\ \mathbf{V}_T \end{bmatrix} \in \mathbb{R}^{16}$$

| Indices (1-based) | Symbol | Dimension | Units | Description |
| :--- | :--- | :--- | :--- | :--- |
| $1\text{--}3$ | $\mathbf{R}_I$ | $3\times 1$ | $\text{m}$ | Interceptor ECI position |
| $4\text{--}6$ | $\mathbf{V}_I$ | $3\times 1$ | $\text{m/s}$ | Interceptor ECI velocity |
| $7$ | $m_I$ | $1\times 1$ | $\text{kg}$ | Interceptor instantaneous mass ($m_I \ge m_{\text{dry}}$) |
| $8\text{--}10$ | $\mathbf{a}_{\text{act}}$ | $3\times 1$ | $\text{m/s}^2$ | Achieved maneuver acceleration (1st-order autopilot lag state) |
| $11\text{--}13$ | $\mathbf{R}_T$ | $3\times 1$ | $\text{m}$ | Target ECI position |
| $14\text{--}16$ | $\mathbf{V}_T$ | $3\times 1$ | $\text{m/s}$ | Target ECI velocity |

*(If autopilot lag is proven negligible during calibration, omit $\mathbf{a}_{\text{act}}$ to reduce to a 13-state vector and set $\mathbf{a}_{\text{act}} \equiv \mathbf{a}_{\text{cmd,sat}}$ instantaneously.)*

### 3.3 Equations of Motion & Environmental Models (ECI)

* **J2 Gravitational Acceleration** (evaluated identically for $\mathbf{R}_I$ and $\mathbf{R}_T$):
  With $r = \|\mathbf{R}\|$ and $f_{J2} = \frac{3}{2} J_2 \left(\frac{R_E}{r}\right)^2$:
  $$\mathbf{a}_{\text{grav}}(\mathbf{R}) = -\frac{\mu}{r^3} \begin{bmatrix} R_x \left(1 + f_{J2}\left(1 - 5\frac{R_z^2}{r^2}\right)\right) \\ R_y \left(1 + f_{J2}\left(1 - 5\frac{R_z^2}{r^2}\right)\right) \\ R_z \left(1 + f_{J2}\left(3 - 5\frac{R_z^2}{r^2}\right)\right) \end{bmatrix}$$

* **Co-Rotating Atmosphere & Air Data:**
  $$H = \max(0,\; \|\mathbf{R}\| - R_E), \qquad \mathbf{V}_{\text{rel}} = \mathbf{V} - \boldsymbol{\omega}_E \times \mathbf{R}, \qquad U = \|\mathbf{V}_{\text{rel}}\|$$
  $$M = \frac{U}{a_s(H)}, \qquad q = \frac{1}{2}\rho(H)\, U^2, \qquad \hat{\mathbf{v}} = \frac{\mathbf{V}_{\text{rel}}}{U}$$

* **Interceptor Dynamics:**
  $$\dot{\mathbf{R}}_I = \mathbf{V}_I$$
  $$\dot{\mathbf{V}}_I = \mathbf{a}_{\text{grav}}(\mathbf{R}_I) + \mathbf{a}_{\text{drag}}(\mathbf{R}_I, \mathbf{V}_I, m_I, \text{throttle}, C_L) + \mathbf{a}_{\text{aero}} + \mathbf{a}_{\text{thr}}$$
  $$\dot{m}_I = -\frac{\|\mathbf{T}\|}{I_{sp}\, g_0} = -\frac{m_I \|\mathbf{a}_{\text{thr}}\|}{I_{sp}\, g_0}$$
  $$\dot{\mathbf{a}}_{\text{act}} = \frac{1}{\tau_{\text{ap}}}\left(\mathbf{a}_{\text{cmd,sat}} - \mathbf{a}_{\text{act}}\right)$$

* **Target Dynamics (Zarchan Ch. 17 $\beta$-Model):**
  $$\dot{\mathbf{R}}_T = \mathbf{V}_T, \qquad \dot{\mathbf{V}}_T = \mathbf{a}_{\text{grav}}(\mathbf{R}_T) - \frac{q_T}{\beta_T}\,\frac{\mathbf{V}_{\text{rel},T}}{U_T}$$

> **Target $\beta_T$ Unit Convention (Critical):**
> This SI formulation uses **mass-based** ballistic coefficient $\beta_T = \dfrac{m_T}{C_{D,T} S_{\text{ref},T}}$ in $\text{kg/m}^2$. Zarchan (Ch. 17) typically uses imperial **weight-based** $\beta = \frac{W}{C_D S}$ in $\text{lb/ft}^2$ (which introduces a factor of $g$ in the drag equation). If external updates supply weight-based $\beta_T$ in $\text{N/m}^2$, divide by $g_0 = 9.80665\;\text{m/s}^2$ on ingest.

### 3.4 Predictive Proportional Navigation (PPN / ZEM — Zarchan Ch. 2 & Ch. 16)
Because gravity curvature and differential atmospheric drag bend both trajectories, classical instantaneous PN accumulates lag error. PPN eliminates separate gravity-compensation and APN feedforward terms by rolling out the full nonlinear ballistic physics at each discrete guidance tick $t$:

1. **Joint 12-State Zero-Effort Rollout:**
   Form $\mathbf{z} = [\mathbf{R}_I;\; \mathbf{V}_I;\; \mathbf{R}_T;\; \mathbf{V}_T] \in \mathbb{R}^{12}$ and integrate forward using **fixed-step 4th-order Runge–Kutta (RK4)** with step $\Delta t_{\text{pred}}$ (typically $0.20\text{--}0.25\text{ s}$) up to horizon $t_{\text{pred,max}}$ (e.g., $50\text{ s}$):
   $$\dot{\mathbf{z}} = \begin{bmatrix} \mathbf{V}_I \\ \mathbf{a}_{\text{grav}}(\mathbf{R}_I) + \mathbf{a}_{\text{drag,off}}(\mathbf{R}_I, \mathbf{V}_I, m_I) \\ \mathbf{V}_T \\ \mathbf{a}_{\text{grav}}(\mathbf{R}_T) - \frac{q_T}{\beta_T}\hat{\mathbf{v}}_T \end{bmatrix}$$
   *(Interceptor mass $m_I$ is held constant at its current value during the zero-effort rollout, with zero thrust and zero lift.)*

2. **CPA Detection & Fractional RK4 Sub-Step Refinement (Zarchan App. A — $t_{go}$ Accuracy):**
   Track range-rate proxy $\dot{\rho}_k = (\mathbf{R}_{T,k} - \mathbf{R}_{I,k}) \cdot (\mathbf{V}_{T,k} - \mathbf{V}_{I,k})$. If $\dot{\rho}_0 \ge 0$ (already opening), immediately return $\mathbf{a}_{\text{cmd}} = \mathbf{0}$. Otherwise, when $\dot{\rho}_{k+1} \ge 0$ while $\dot{\rho}_k < 0$, compute the fractional crossing step:
   $$h_{\text{sub}} = \text{clip}\!\left(\frac{-\dot{\rho}_k}{\dot{\rho}_{k+1} - \dot{\rho}_k + \epsilon},\; 0,\; 1\right)\Delta t_{\text{pred}}$$
   Take **one fractional RK4 step** of size $h_{\text{sub}}$ from $\mathbf{z}_k$ to obtain $\mathbf{z}_{\text{CPA}}$, yielding accurate time-to-go $t_{go} = t_{\text{rel},k} + h_{\text{sub}}$ and Zero-Effort Miss:
   $$\mathbf{ZEM}(t) = \mathbf{R}_{T,\text{CPA}} - \mathbf{R}_{I,\text{CPA}}$$

3. **Projection & Command Law:**
   * **Terminal Singularity Guard:** If $t_{go} < t_{go,\min}$ (typically $0.15\text{--}0.30\text{ s}$), return $\mathbf{a}_{\text{cmd}} = \mathbf{0}$ to prevent $1/t_{go}^2$ blowup.
   * **Projection Modes:**
     * `VREL` (default for aero-blended vehicles): $\mathbf{ZEM}_{\perp} = \mathbf{ZEM} - (\mathbf{ZEM}\cdot\hat{\mathbf{v}}_I)\hat{\mathbf{v}}_I$
     * `LOS` (classical perpendicular-to-LOS PN): $\mathbf{ZEM}_{\perp} = \mathbf{ZEM} - (\mathbf{ZEM}\cdot\hat{\mathbf{r}})\hat{\mathbf{r}}$
     * `FULL` (all-axis axial + lateral thruster divert): $\mathbf{ZEM}_{\perp} = \mathbf{ZEM}$
   * **PPN Command:**
     $$\mathbf{a}_{\text{cmd}} = \frac{N_{\text{ppn}}}{t_{go}^2}\,\mathbf{ZEM}_{\perp}$$
     where $N_{\text{ppn}} \in [3, 5]$ is the effective navigation ratio.
   * **Optional Optimal-Guidance Upgrade (Zarchan Ch. 8):** If autopilot lag $\tau_{\text{ap}}$ is large relative to $t_{go}$ in the terminal phase, $\mathbf{ZEM}$ can be augmented with the current achieved-acceleration decay term $-\tau_{\text{ap}}^2 \psi(t_{go}/\tau_{\text{ap}})\mathbf{a}_{\text{act}}$ and a $t_{go}/\tau_{\text{ap}}$-dependent navigation gain. Start with baseline PPN and only add this if terminal miss residuals indicate lag-induced divergence.

### 3.5 Decoupled Steering, Saturation, Autopilot Lag, & Coupled Drag
Inside Layer 3, every derivative evaluation executes the following deterministic sequence:

1. **Physical Acceleration Ceiling $a_{\max}(q)$ (Zarchan Ch. 6 & Ch. 11):**
   * Aerodynamic lift ceiling (active when `allowAeroSteer = true`, $U_I > 1\text{ m/s}$, and $q_I > q_{\text{aero,min}}$):
     $$a_{\text{aero,cap}}(q_I, m_I) = \min\!\left(q_I \frac{S_{\text{ref}}}{m_I} C_{L,\max},\; a_{\text{struct,max}}\right)$$
     where $a_{\text{struct,max}} = n_{\max} g_0$. Otherwise $a_{\text{aero,cap}} = 0$.
   * Thruster divert ceiling (active when $m_I > m_{\text{dry}}$ and $T_{\max} > 0$):
     $$a_{\text{thr,cap}}(m_I) = \frac{T_{\max}}{m_I}$$
   * Total structural/combined cap and command saturation:
     $$a_{\text{tot,cap}} = \min\!\left(a_{\text{struct,max}},\; a_{\text{aero,cap}} + a_{\text{thr,cap}}\right), \qquad \mathbf{a}_{\text{cmd,sat}} = \mathbf{a}_{\text{cmd}} \cdot \min\!\left(1,\; \frac{a_{\text{tot,cap}}}{\max(\|\mathbf{a}_{\text{cmd}}\|,\, \epsilon)}\right)$$

2. **First-Order Autopilot Lag (Zarchan Ch. 3):**
   $$\dot{\mathbf{a}}_{\text{act}} = \frac{\mathbf{a}_{\text{cmd,sat}} - \mathbf{a}_{\text{act}}}{\tau_{\text{ap}}}$$
   *(If multi-flight calibration against high-deceleration targets shows systematic phase lag near intercept, this single-time-constant lag can be upgraded to a 2nd-order or higher-order binomial lag per Zarchan Ch. 19 without altering Layers 1 or 2.)*

3. **Aero-First / Thruster-Residual Allocation:**
   * **Aerodynamic Lift (Zero Fuel Burn):** Project achieved acceleration orthogonal to $\hat{\mathbf{v}}_I$:
     $$\mathbf{a}_{\perp} = \mathbf{a}_{\text{act}} - (\mathbf{a}_{\text{act}}\cdot\hat{\mathbf{v}}_I)\hat{\mathbf{v}}_I, \qquad \mathbf{a}_{\text{aero}} = \mathbf{a}_{\perp} \cdot \min\!\left(1,\; \frac{a_{\text{aero,cap}}}{\max(\|\mathbf{a}_{\perp}\|,\, \epsilon)}\right)$$
     $$C_{L,\text{used}} = \frac{\|\mathbf{a}_{\text{aero}}\|}{\max\!\left(q_I \frac{S_{\text{ref}}}{m_I},\; \epsilon\right)}$$
   * **Thruster Divert (Residual or Thin-Air Authority):**
     $$\mathbf{a}_{\text{rem}} = \mathbf{a}_{\text{act}} - \mathbf{a}_{\text{aero}}$$
     If $a_{\text{thr,cap}} > 0$ and $\|\mathbf{a}_{\text{rem}}\| > a_{\text{deadband}}$:
     $$\mathbf{a}_{\text{thr}} = \mathbf{a}_{\text{rem}} \cdot \min\!\left(1,\; \frac{a_{\text{thr,cap}}}{\|\mathbf{a}_{\text{rem}}\|}\right), \qquad T = m_I \|\mathbf{a}_{\text{thr}}\|, \qquad \text{throttle} = \min\!\left(1,\; \frac{T}{T_{\max}}\right)$$
     Otherwise $\mathbf{a}_{\text{thr}} = \mathbf{0}$, $\text{throttle} = 0$, $\dot{m}_I = 0$.
     *(Optional Pulsed-Thruster Variant — Zarchan Ch. 16: For non-throttleable bang-bang divert thrusters, replace continuous scaling with a hysteresis deadband that commands either $0$ or $T_{\max}/m_I$ strictly inside this allocation block.)*

4. **Coupled Drag & Energy Bleed:**
   * **Live $S_{\text{ref}}/m_I(t)$:** Never cache a constant $S_{\text{ref}}/m_0$; compute $S_{\text{ref}}/m_I(t)$ live at every step so drag deceleration rises accurately as propellant burns.
   * **Effective Drag Coefficient:**
     $$C_{D,\text{eff}} = \max\!\Big(C_{D,\min},\; C_{D0}(M, H)\cdot\big(1 - \text{throttle}\cdot p_{\text{on}}\big) + k_{\text{induced}}\, C_{L,\text{used}}^2\Big)$$
     $$\mathbf{a}_{\text{drag}} = -q_I \left(\frac{S_{\text{ref}}}{m_I}\right) C_{D,\text{eff}}\,\hat{\mathbf{v}}_I$$
     *(Alternatively, for physics-based table inversion, invert $(M, \alpha) \to C_L$ using $C_{L,\text{used}}$ to obtain $\alpha_{\text{man}}(t)$ and evaluate your aerodynamic tables directly at $\alpha_{\text{man}}(t)$, applying the power-on base-drag reduction $p_{\text{on}}$ or a dedicated power-on $C_A$ table.)*

### 3.6 Frame Conversion (ECEF to ECI)
When external updates arrive in ECEF at elapsed time $t$, convert once at the Layer 1 boundary:
$$\mathbf{C}_z(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad \theta = \omega_E t$$
$$\mathbf{R}_{\text{ECI}} = \mathbf{C}_z(\theta)\,\mathbf{R}_{\text{ECEF}}, \qquad \mathbf{V}_{\text{ECI}} = \mathbf{C}_z(\theta)\,\mathbf{V}_{\text{ECEF}} + \boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$$
*(Omitting the transport velocity term $\boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$ introduces up to $\sim 465\text{ m/s}$ error near the equator.)*

---

## 4. Integrating with Your Existing Propagator Architecture

Your existing 6-state ballistic propagator, gravity model, atmosphere model, and aerodynamic drag tables remain independent modules connected to the guided framework through thin adapter interfaces:

* **Shared Environment Contract:** Both the interceptor and the $\beta$-target invoke the exact same gravity and atmosphere functions, guaranteeing zero environmental drift between vehicles.
* **Drag Adapter Contract:** Rather than editing your existing table-based drag function, a thin wrapper queries your baseline power-off $C_{D0}$ and dynamic pressure $q$, applies the calibrated power-on base-drag reduction ($p_{\text{on}}$) and maneuver-induced drag ($k_{\text{induced}} C_L^2$), and scales by live $S_{\text{ref}} / m_I(t)$.
* **Three Roles of the Baseline 6-State Ballistic Propagator:** Your existing windowed propagator is reused without structural modification to:
  1. Propagate the $\beta$-target standalone (when $\beta_T > 0$ is supplied).
  2. Spawn unguided ballistic shadow branches from each update epoch $t_k$ to the end of the horizon $t_{\text{end}}$.
  3. Execute Step-2 open-loop replay during calibration (injecting recorded Hi-Fi maneuver acceleration, mass, throttle, and $C_L$ as time-interpolated inputs).

### Numerical Best Practices for Adaptive Integration
* **State-Scaled Tolerances:** Never use coarse default relative tolerances (e.g., $10^{-3}$) in ECI, as they permit kilometer-scale errors at Earth radius. Use $\text{RelTol} = 10^{-9}$, a bounded maximum step size ($\Delta t_{\max} = 0.25\text{ s}$), and a 16-element `AbsTol` vector: $10^{-3}\text{ m}$ for positions, $10^{-4}\text{ m/s}$ for velocities, $10^{-4}\text{ kg}$ for mass, and $10^{-3}\text{ m/s}^2$ for $\mathbf{a}_{\text{act}}$.
* **Solver Events for Discontinuities:** Never hide hard state switches inside the ODE derivative function. Register four terminal events on the adaptive solver:
  1. **Intercept / CPA:** $g_1(\mathbf{y}) = (\mathbf{R}_T - \mathbf{R}_I)\cdot(\mathbf{V}_T - \mathbf{V}_I) = 0$, direction $= +1$ (rising).
  2. **Propellant Burnout:** $g_2(\mathbf{y}) = m_I - m_{\text{dry}} = 0$, direction $= -1$ (falling, disabled once empty). On trigger, clamp $m_I = m_{\text{dry}}$, set `fuelEmpty = true`, and restart the remaining coast sub-segment cleanly.
  3. **Interceptor Ground Impact:** $g_3(\mathbf{y}) = \|\mathbf{R}_I\| - R_E = 0$, direction $= -1$.
  4. **Target Ground Impact:** $g_4(\mathbf{y}) = \|\mathbf{R}_T\| - R_E = 0$, direction $= -1$.
* **Window Stitching & Unclipped Target Segments:** When stitching consecutive windows $[t_k, t_{k+1}]$, drop the duplicate boundary timestamp on the master time vector so `t` remains strictly monotonic for interpolation—**except** store each window’s full, unclipped target trajectory (`target_segments`) starting at $\mathbf{R}_T(t_k^+)$ so 3D plots accurately display target tracks originating directly on every update marker with measurement snaps between windows.
* **Post-Pass Telemetry:** Never log accelerations inside the ODE derivative callback (rejected adaptive trial probes corrupt the log). Re-evaluate all accelerations and diagnostics in a clean post-pass loop over only the accepted output timestamps.

---

## 5. High-Fidelity to 3-DOF Calibration & Fine-Tuning Playbook

### 5.1 Multi-Flight Calibration Strategy (Why One Flight Isn't Enough)
A single high-fidelity flight is ideal for debugging the pipeline end-to-end, but calibrating all six surrogate parameters ($p_{\text{on}}$, $k_{\text{induced}}$, $I_{sp}$, $C_{L,\max}$, $\tau_{\text{ap}}$, $N_{\text{ppn}}$) on a single trajectory exposes the model to four system-identification pitfalls:

1. **Parameter Confounding (Drag Collinearity):** If thrusters fire simultaneously with high aerodynamic lift in one flight, regression cannot cleanly separate induced drag ($k_{\text{induced}}$) from power-on base-drag reduction ($p_{\text{on}}$). Multiple parameter pairs will fit that single flight equally well and diverge elsewhere.
2. **Uncensored Actuation Ceilings:** Extracting $C_{L,\max}$ from a single run only reflects the highest $C_L$ that run *demanded*. If aerodynamic lift never saturated, the airframe’s true turning envelope will be underestimated.
3. **Regime Lock-In:** One trajectory cuts through a narrow band of Mach, altitude, and dynamic pressure $q$. Induced-drag factors vary with Mach, and aerodynamic autopilot lag slows as $q$ drops.
4. **Overfitting $N_{\text{ppn}}$:** Tuning $N_{\text{ppn}}$ on a single engagement lets it absorb quirks specific to that single geometry or track bias rather than capturing the true guidance gain.

Because this is a physics-based **gray-box** surrogate with only ~6 scalar knobs, you do not need a massive dataset. Aim for **3–5 diverse calibration flights** plus **2–3 untouched blind validation flights**:

| Flight Role | Scenario Design | Primary Parameters Isolated |
| :--- | :--- | :--- |
| **Cal 1 — Nominal** | Typical engagement spanning both aero and thruster regimes | Baseline sanity check & $N_{\text{ppn}}$ |
| **Cal 2 — High-$q$ Hard Turn** | Lower altitude, large off-axis target (heavy aero lift, minimal thrust) | $C_{L,\max}$, $k_{\text{induced}}$, aero $\tau_{\text{ap}}$ |
| **Cal 3 — Low-$q$ Thruster Divert** | High altitude / thin air, strong divert burn | $I_{sp}$, $p_{\text{on}}$ |
| **Cal 4 — Stress / Late Update** | Large late target jump or high crossing speed | Saturation transitions & $N_{\text{ppn}}$ |
| **Val 1–3 — Blind Holdouts** | Unseen loft angles, crossing geometries, and update cadences | True generalization check (never used in fitting) |

### 5.2 Required Hi-Fi Export Schema (Per Flight)
Export each high-fidelity flight as a single time-aligned dataset in **SI units and ECI**, sampled at **20–50 Hz** so thruster pulses and autopilot rise times are resolved:

* **Tier 1 (Must-Have):** Master clock $t$, interceptor state $(\mathbf{R}_I, \mathbf{V}_I, m_I)$, specific force $\mathbf{a}_{\text{nongrav}} = \mathbf{a}_{\text{tot}} - \mathbf{a}_{\text{grav}}$ in ECI, target state $(\mathbf{R}_T, \mathbf{V}_T)$, and thruster state (`thruster_on`, $T_{\text{mag}}$, or $\mathbf{T}_{\text{ECI}}$).
* **Tier 2 (High-Leverage — Removes Guesswork):** Force breakdown ($\mathbf{a}_{\text{drag}}$, $\mathbf{a}_{\text{lift}}$, $\mathbf{a}_{\text{thrust}}$ in ECI), aero/atmosphere states ($q$, $M$, $\rho$, $\alpha$, $\beta$), guidance internals ($\mathbf{a}_{\text{cmd,sat}}$, $t_{go}$, $\mathbf{ZEM}$), and the exact periodic update stream $(t_k, \mathbf{R}_{T,k}, \mathbf{V}_{T,k}, \beta_{T,k}, \mathbf{R}_{I,k}, \mathbf{V}_{I,k})$.
* **Header Metadata:** $m_0$, $m_{\text{dry}}$, $S_{\text{ref}}$, $T_{\max}$, $a_{\text{struct,max}}$, $q_{\text{aero,min}}$, thruster deadband $a_{\text{deadband}}$, target $\beta_T$ (with explicit units), Earth constants ($\mu, R_E, J_2, \omega_E$), and guidance timing ($\Delta t_g, t_{go,\min}$).
* **Fallbacks When Internal Subsystems Aren't Exported:** If separate drag/lift vectors are unavailable, subtract $\mathbf{a}_{\text{thrust}}$ from $\mathbf{a}_{\text{nongrav}}$, project the remainder along $-\hat{\mathbf{v}}_I$ to recover drag, and take the orthogonal component as lift. If $\mathbf{a}_{\text{cmd,sat}}$ is not logged, run Steps 1–2 normally and jointly tune $\tau_{\text{ap}}$ and $N_{\text{ppn}}$ in Step 4 against the closed-loop trajectories.

### 5.3 Five-Step Multi-Flight Calibration Workflow
Fit the surrogate from the inside out—verifying environment and drag open-loop before closing the PPN guidance loop:

| Step | Goal | Multi-Flight Fitting Procedure | Mathematical Formulation / Exit Criterion |
| :--- | :--- | :--- | :--- |
| **1. Environment & Target $\beta$ Check** | Eliminate baseline drift | Evaluate your gravity, atmosphere, and 6-state $\beta$-target propagator across every calibration flight. | Confirm $\rho$, $M$, $q$, $\mathbf{a}_{\text{grav}}$, and target trajectory match Hi-Fi ($<1\%$) before fitting any vehicle parameters. |
| **2. Stacked Drag Polar, $I_{sp}$, & Open-Loop Replay** | Match speed & energy bleed | Filter valid aerodynamic samples ($q S_{\text{ref}}/m > 10^{-3}$) across **all calibration flights**, stack $C_{D,\text{obs}} = \|\mathbf{a}_{\text{drag}}\|/(q S_{\text{ref}}/m)$, $C_{L,\text{obs}} = \|\mathbf{a}_{\text{lift}}\|/(q S_{\text{ref}}/m)$, baseline $C_{D0}$, and throttle. Solve one stacked linear least-squares regression. Compute effective $I_{sp}$ across all burning flights. Replay each flight open-loop with recorded Hi-Fi maneuver accel. | $$C_{D,\text{obs}} - C_{D0} = \begin{bmatrix} -C_{D0}\cdot\text{throttle} & C_{L,\text{obs}}^2 \end{bmatrix}\begin{bmatrix} p_{\text{on}} \\ k_{\text{induced}} \end{bmatrix}$$ $$I_{sp} = \frac{\sum_j \int T_{\text{mag},j}\, dt}{g_0 \sum_j (m_{0,j} - m_{\text{end},j})}$$ Open-loop position and velocity errors should collapse by orders of magnitude. |
| **3. Actuator Envelope & Autopilot Lag Discovery** | Match turning authority & delay | Stack $C_{L,\text{obs}}$ across all calibration flights (especially high-$q$ hard turns) to extract the upper envelope $C_{L,\max}$ (e.g., 99th percentile during active turns). Fit a 1st-order discrete exponential filter $\mathbf{a}_{i+1} = e^{-\Delta t/\tau}\mathbf{a}_i + (1 - e^{-\Delta t/\tau})\mathbf{a}_{\text{cmd,sat},i}$ across all flights against Hi-Fi achieved maneuver accel ($\mathbf{a}_{\text{lift}} + \mathbf{a}_{\text{thrust}}$). | $$\tau_{\text{ap}}^* = \arg\min_{\tau} \sum_{j=1}^{M} \left\|\mathbf{a}_{\text{lag}}^{(j)}(\tau) - \mathbf{a}_{\text{act,HiFi}}^{(j)}\right\|_2^2$$ **Note:** You do not model the full autopilot—you *discover* $\tau_{\text{ap}}$ from logs, then retain the 1st-order lag state in Layer 3 to reproduce that delay (only omit it if $\tau_{\text{ap}}$ is negligible for your error budget). |
| **4. Multi-Flight Closed-Loop PPN Tuning** | Match macro curvature & timing | Lock in $(p_{\text{on}}, k_{\text{induced}}, I_{sp}, C_{L,\max}, \tau_{\text{ap}})$ and disable ballistic shadow branches for speed. Run bounded scalar optimization over $N_{\text{ppn}}$ minimizing aggregated trajectory RMSE and intercept-time error across all $M$ calibration flights. | $$J(N_{\text{ppn}}) = \frac{1}{M}\sum_{j=1}^{M}\Big(\text{RMSE}\big(\mathbf{R}_{I,\text{3DOF}}^{(j)} - \mathbf{R}_{I,\text{HiFi}}^{(j)}\big) + w_t\big|t_{\text{end,3DOF}}^{(j)} - t_{\text{end,HiFi}}^{(j)}\big|\Big)$$ *(Use $\max_j$ instead of mean for minimax worst-case guarantees.)* |
| **5. Blind Holdout Validation & Refinement** | Verify generalization | Freeze all fitted scalars and evaluate on **2–3 untouched blind validation flights**. Inspect residual patterns across regimes. | If all calibration and blind flights meet the error budget, stop. If residuals cluster in one regime (e.g., low-$q$ lag or transonic drag), promote **only that scalar** to a 1D lookup table (e.g., $\tau_{\text{ap}}(q)$ or $k_{\text{induced}}(M)$). |

---

## 6. Verification Plots & Success Criteria

A 3-DOF surrogate is not meant to replicate millisecond 6-DOF body oscillations; it is verified when it matches the **macro 3D trajectory, energy/speed history, propellant budget, and intercept timing** across both calibration and blind holdout flights. Always inspect three diagnostic views:

1. **3D ECI Ballistic-vs-Guided-vs-Hi-Fi View:**
   Overlay the Hi-Fi truth interceptor, the calibrated 3-DOF PPN track, the unbiased Hi-Fi target truth, the **unclipped per-window propagated target segments** (originating directly on each update marker with dotted measurement snaps between windows), and the **dashed ballistic shadow branches** spawned from each update (clipped to $t_{\text{final}}$ with open markers at the avoided miss points).
2. **Subsystem Calibration Diagnostics (2×2):**
   * *Open-Loop Replay Error:* Position and velocity error vs. time before and after drag calibration.
   * *Effective $C_D$ Polar Fit:* Hi-Fi observed $C_D$ vs. calibrated 3-DOF drag polar.
   * *Autopilot Lag Identification:* Saturated command, Hi-Fi achieved maneuver accel, and 1st-order $\tau_{\text{ap}}$ fit.
   * *Dynamic-Pressure Turning Envelope:* Hi-Fi achieved aero lift vs. fitted $a_{\text{aero,max}}(q)$ ceiling.
3. **Closed-Loop PPN Telemetry Scorecard (2×2):**
   * *Closed-Loop Trajectory Agreement:* 3D position and velocity difference vs. Hi-Fi truth across the engagement.
   * *Aero-to-Thruster Handoff:* 3-DOF vs. Hi-Fi aerodynamic lift and divert thrust split.
   * *Dynamic Pressure $q$ & Mass $m_I$:* Confirming fuel-burn parity and dry-mass margin.
   * *PPN Convergence:* Log-scale $\|\mathbf{ZEM}\|$ decay and predicted $t_{go}$ convergence to zero.