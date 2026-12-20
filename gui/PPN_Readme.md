# 3-DOF ECI Trajectory Propagator with Predictive Proportional Navigation (PPN)
## Architecture Blueprint & High-Fidelity Calibration Playbook

This document is a complete architectural and methodological reference for extending a validated 6-state Earth-Centered Inertial (ECI) ballistic trajectory propagator into a **3-DOF guided interceptor + $\beta$-target engagement simulation** using **Predictive Proportional Navigation (PPN / Zero-Effort Miss)**, and systematically calibrating it against multiple high-fidelity (6-DOF) reference flights.

---

## 1. Core Philosophy & Scope

* **3-DOF Surrogate Approach:** Rather than modeling rotational equations of motion, inertia tensors, or aerodynamic moment tables, the 3-DOF model applies **capped, lagged lateral/divert acceleration directly** to a point mass in ECI. Angle of attack $\alpha$ is only needed to model the **energy bleed (induced drag)** of a turn, not to propagate body attitude.
* **Pure ECI Dynamics:** All equations of motion integrate in ECI so Newton's second law applies without Coriolis or centrifugal pseudo-forces. Any Earth-fixed (ECEF) sensor updates are converted strictly at the outer update boundary.
* **Reuse Existing Physics:** Your existing gravity, atmosphere, altitude, and table-based drag models remain separate, untouched modules called through clean wrapper interfaces. The target reuses the exact same gravity and atmosphere models, replacing aerodynamic tables with a supplied ballistic coefficient $\beta_T$.

---

## 2. System Architecture

The simulation is organized into **three decoupled layers** so that discrete sensor updates, predictive rollouts, and adaptive numerical integration never conflict:

```text
+===========================================================================+
| LAYER 1: OUTER PERIODIC UPDATE LOOP (Discrete Sensor / Track Cadence)     |
|  - Ingests periodic updates at t_k: (R_T, V_T, beta_T) and optional       |
|    interceptor nav re-seed (R_I, V_I)                                     |
|  - Converts ECEF -> ECI (with omega_E x R_ECI transport velocity)         |
|  - Spawns un-guided ballistic shadow branch from each update for plotting |
|  - Preserves unclipped per-window target segments starting on each update |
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
| LAYER 3: INNER ADAPTIVE PROPAGATOR (Adaptive RK45, Stacked 13-16 States)  |
|  - Integrates Interceptor [R_I; V_I; m_I; (a_act)] + Target [R_T; V_T]    |
|  - Steering/Actuator applies a_max(q), orthogonality, lag tau, fuel burn  |
|  - Coupled Drag applies live S_ref/m(t), induced drag, & power-on credit  |
|  - Solver Events cleanly halt on CPA, fuel burnout (m <= m_dry), or impact|
+===========================================================================+
```

> **Critical Architectural Rule — Never Nest Adaptive Solvers:**
> Do **not** run an adaptive solver for the PPN zero-effort rollout *inside* the main adaptive derivative callback. Nested adaptive solvers will crawl and can trigger step-size thrashing. Instead, step the main adaptive integrator across discrete guidance intervals $[t_g,\, t_g + \Delta t_g]$ (e.g., $\Delta t_g = 0.1\text{--}1.0\text{ s}$), run a fast **fixed-step RK4** predictor at the start of each guidance tick, and hold $\mathbf{a}_{\text{cmd}}$ constant (feeding it into the first-order lag state) across that guidance interval.

---

## 3. Mathematical Formulation

### 3.1 State Vector
Stack both vehicles into a single state vector so both advance synchronously in ECI with zero interpolation error:

* **Baseline 13-State Vector (Instantaneous Actuator):**
  $$\mathbf{y} = \begin{bmatrix} \mathbf{R}_I \\ \mathbf{V}_I \\ m_I \\ \mathbf{R}_T \\ \mathbf{V}_T \end{bmatrix} \in \mathbb{R}^{13}$$
* **16-State Vector (3-DOF + First-Order Autopilot Lag $\tau$):**
  Augment $\mathbf{y}$ with the 3-element achieved maneuver acceleration $\mathbf{a}_{\text{act}} \in \mathbb{R}^3$ to reproduce airframe pitch/fin/valve response without 6-DOF rotational states:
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
> This equation requires **mass-based** ballistic coefficient $\beta_T = \dfrac{m_T}{C_{D,T} S_{\text{ref},T}}$ in $\text{kg/m}^2$. If external updates supply **weight-based** $\beta_T$ in $\text{N/m}^2$ (or $\text{lb/ft}^2$), divide by $g_0 = 9.80665\;\text{m/s}^2$ (after converting to SI) on ingest.

### 3.3 Predictive Proportional Navigation (PPN / ZEM)
At each discrete guidance tick $t$:
1. **Zero-Effort Rollout:** Starting from current $(\mathbf{R}_I, \mathbf{V}_I, m_I)$ and $(\mathbf{R}_T, \mathbf{V}_T)$, propagate both forward with a fast fixed-step RK4 (e.g., $\Delta t_{\text{pred}} = 0.2\text{--}0.5\text{ s}$) with **zero maneuver acceleration** until range rate $\mathbf{r}_{\text{pred}} \cdot \mathbf{v}_{\text{pred}}$ crosses from negative (closing) to positive (opening). Refine the exact crossing time with a fractional sub-step to obtain predicted time-to-go $t_{go}$.
2. **Zero-Effort Miss ($\mathbf{ZEM}$):**
   $$\mathbf{ZEM}(t) = \mathbf{R}_{T,\text{pred}}(t + t_{go}) - \mathbf{R}_{I,\text{bal}}(t + t_{go})$$
3. **Guidance Command:**
   $$\mathbf{a}_{\text{cmd}} = \frac{N}{t_{go}^2}\,\mathbf{ZEM}_{\perp}$$
   * **Projection:** For lateral-only (aero or perpendicular divert) steering, project $\mathbf{ZEM}$ perpendicular to $\hat{\mathbf{V}}_{\text{rel}}$ or the line-of-sight unit vector $\hat{\mathbf{r}}$:
     $$\mathbf{ZEM}_{\perp} = \mathbf{ZEM} - (\mathbf{ZEM} \cdot \hat{\mathbf{u}})\hat{\mathbf{u}}$$
     If axial thruster divert is permitted, use full 3D $\mathbf{ZEM}$.
   * **Terminal Singularity Guard:** Because $1/t_{go}^2 \to \infty$ as $t_{go} \to 0$, freeze or zero $\mathbf{a}_{\text{cmd}}$ once $t_{go} < t_{go,\min}$ (typically $0.1\text{--}0.5\text{ s}$).

### 3.4 Decoupled Steering, Dynamic Pressure ($q$), & Drag Coupling
Keep **Guidance** (computes ideal $\mathbf{a}_{\text{cmd}}$) strictly separate from **Steering/Actuation** (enforces physical limits):

1. **Aerodynamic Steering (High-$q$ Regime):**
   * Lift must be orthogonal to air-relative velocity: $\mathbf{a}_{\perp} = \mathbf{a}_{\text{act}} - (\mathbf{a}_{\text{act}} \cdot \hat{\mathbf{V}}_{\text{rel}})\hat{\mathbf{V}}_{\text{rel}}$.
   * Cap magnitude by dynamic-pressure authority and structural load limit:
     $$a_{\text{aero,max}}(q) = \min\!\left(q \frac{S_{\text{ref}}}{m_I} C_{L,\max},\; n_{\max} g_0\right)$$
   * Burns zero propellant.
2. **Thruster Divert (Low-$q$ / Residual Command):**
   * Covers any residual command $\mathbf{a}_{\text{rem}} = \mathbf{a}_{\text{act}} - \mathbf{a}_{\text{aero}}$ above a thruster deadband (or the entire command when aerodynamic steering is disabled or $q$ falls below the aero floor).
   * Capped by $a_{\text{thr,max}} = T_{\max} / m_I$ while $m_I > m_{\text{dry}}$; sets throttle $\in [0, 1]$ and mass flow $\dot{m}_I$.
3. **Coupled Drag & Energy Bleed:**
   * **Live $S_{\text{ref}}/m(t)$:** Do **not** use a cached constant $S_{\text{ref}} / m_0$. Pass live $m_I(t)$ into the drag interface so drag acceleration rises accurately as propellant burns.
   * **Power-On Base-Drag Reduction:** When an aft thruster fires, scale baseline axial/total drag by $(1 - \text{throttle} \cdot p_{\text{on}})$ or query a dedicated power-on axial table.
   * **Maneuver-Induced Drag (Two Options):**
     * *Option A (Table Inversion — Physics-Based):* Compute $C_{L,\text{req}} = \frac{m_I \|\mathbf{a}_{\text{aero}}\|}{q S_{\text{ref}}}$, invert your $(M, \alpha) \to C_L$ table to find $\alpha_{\text{man}}(t)$, and evaluate drag at $\alpha_{\text{man}}(t)$.
     * *Option B (Empirical Drag Polar — Fast Output-Matching):* Keep baseline ballistic $C_{D0}$ and add $\Delta C_D = k_{\text{induced}}\, C_{L,\text{req}}^2$, tuning $k_{\text{induced}}$ against high-fidelity velocity curves.

### 3.5 Frame Conversion (ECEF to ECI)
When external updates arrive in ECEF, convert once at the update boundary using WGS-84 Earth rate $\boldsymbol{\omega}_E = [0,\; 0,\; 7.292115\times 10^{-5}]^T\;\text{rad/s}$:
$$\mathbf{R}_{\text{ECI}} = \mathbf{C}_z(\omega_E t)\,\mathbf{R}_{\text{ECEF}}, \qquad \mathbf{V}_{\text{ECI}} = \mathbf{C}_z(\omega_E t)\,\mathbf{V}_{\text{ECEF}} + \boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$$
*(Omitting $\boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$ introduces up to $\sim 465\text{ m/s}$ velocity error near the equator.)*

---

## 4. Integrating with Your Existing Propagator Architecture

Your existing ballistic propagator, gravity model, atmosphere model, and aerodynamic drag tables remain independent modules connected to the guided framework through a thin adapter/wrapper contract:

* **Gravity & Atmosphere Reuse:** Both the interceptor and the $\beta$-target call the exact same gravity and atmosphere interfaces, guaranteeing zero environmental drift between vehicles.
* **Drag Wrapper Interface:** Instead of modifying your existing table-based drag module, a thin wrapper queries your baseline power-off $C_D$ and dynamic pressure $q$, applies the calibrated power-on base-drag reduction and induced-drag penalty ($k_{\text{induced}} C_L^2$), and scales the resulting force by live $S_{\text{ref}} / m_I(t)$ rather than a fixed initial mass.
* **Windowed Ballistic Compatibility:** The baseline 6-state ballistic propagator retains its standard window interface and is reused directly for three roles: (1) propagating the $\beta$-target, (2) spawning unguided ballistic shadow branches at each update epoch, and (3) executing open-loop replay during calibration.

### Numerical Best Practices for Adaptive Integration
* **Tolerances:** Never use coarse default relative tolerances (e.g., $10^{-3}$) in ECI, as they permit kilometer-scale position errors at Earth radius. Use $\text{RelTol} = 10^{-9}$ and a state-scaled $\text{AbsTol}$ vector ($10^{-3}\text{ m}$ for positions, $10^{-4}\text{ m/s}$ for velocities, $10^{-4}\text{ kg}$ for mass), with a bounded maximum step size (e.g., $0.25\text{ s}$).
* **Use Solver Events for Discontinuities:** Monitor CPA ($\mathbf{r}\cdot\mathbf{v} = 0$, rising), propellant burnout ($m_I - m_{\text{dry}} = 0$, falling), and ground impact ($H = 0$, falling) via solver events rather than hard conditional branches inside the derivative function. On burnout, halt cleanly at the exact exhaustion instant, clamp $m_I = m_{\text{dry}}$, disable thrust, and restart the remaining coast segment.
* **Post-Pass Telemetry:** Never log accelerations inside the derivative callback, as rejected adaptive trial probes will corrupt the history. Re-evaluate accelerations in a clean post-pass over only the accepted output timestamps.

---

## 5. High-Fidelity to 3-DOF Calibration & Fine-Tuning Playbook

### 5.1 Multi-Flight Calibration Strategy (Why One Flight Isn't Enough)
A single high-fidelity flight is ideal for debugging the pipeline end-to-end, but calibrating all six surrogate parameters ($p_{\text{on}}$, $k_{\text{induced}}$, $I_{sp}$, $C_{L,\max}$, $\tau$, $N_{\text{ppn}}$) on a single trajectory exposes the model to four system-identification pitfalls:

1. **Parameter Confounding (Drag Collinearity):** If thrusters fire simultaneously with high aerodynamic lift in one flight, regression cannot cleanly separate induced drag ($k_{\text{induced}}$) from power-on base-drag reduction ($p_{\text{on}}$). Multiple parameter pairs will fit that single flight equally well and diverge elsewhere.
2. **Uncensored Actuation Ceilings:** Extracting $C_{L,\max}$ from a single run only reflects the highest $C_L$ that run *demanded*. If aerodynamic lift never saturated, the airframe's true turning envelope will be underestimated.
3. **Regime Lock-In:** One trajectory cuts through a narrow band of Mach, altitude, and dynamic pressure $q$. Induced-drag factors vary with Mach, and aerodynamic autopilot lag slows as $q$ drops.
4. **Overfitting $N_{\text{ppn}}$:** Tuning $N_{\text{ppn}}$ on a single engagement lets it absorb quirks specific to that single geometry or track bias rather than capturing the true guidance gain.

Because this is a physics-based **gray-box** surrogate with only ~6 scalar knobs, you do not need a massive dataset. Aim for **3–5 diverse calibration flights** plus **2–3 untouched blind validation flights**:

| Flight Role | Scenario Design | Primary Parameters Isolated |
| :--- | :--- | :--- |
| **Cal 1 — Nominal** | Typical engagement spanning both aero and thruster regimes | Baseline sanity check & $N_{\text{ppn}}$ |
| **Cal 2 — High-$q$ Hard Turn** | Lower altitude, large off-axis target (heavy aero lift, minimal thrust) | $C_{L,\max}$, $k_{\text{induced}}$, aero $\tau$ |
| **Cal 3 — Low-$q$ Thruster Divert** | High altitude / thin air, strong divert burn | $I_{sp}$, $p_{\text{on}}$ |
| **Cal 4 — Stress / Late Update** | Large late target jump or high crossing speed | Saturation transitions & $N_{\text{ppn}}$ |
| **Val 1–3 — Blind Holdouts** | Unseen loft angles, crossing geometries, and update cadences | True generalization check (never used in fitting) |

### 5.2 Ideal Baseline Flight Export Checklist (Per Flight)
Export each high-fidelity flight as a time-aligned dataset in **SI units and ECI**, sampled at **20–50 Hz** so thruster pulses and autopilot rise times are resolved:

* **Tier 1 (Must-Have):** Master clock $t$, interceptor state $(\mathbf{R}_I, \mathbf{V}_I, m_I)$, specific force $\mathbf{a}_{\text{nongrav}} = \mathbf{a}_{\text{tot}} - \mathbf{a}_{\text{grav}}$ in ECI, target state $(\mathbf{R}_T, \mathbf{V}_T)$, and thruster state (`thruster_on`, $T_{\text{mag}}$, or $\mathbf{T}_{\text{ECI}}$).
* **Tier 2 (High-Leverage — Removes Guesswork):** Force breakdown ($\mathbf{a}_{\text{drag}}$, $\mathbf{a}_{\text{lift}}$, $\mathbf{a}_{\text{thrust}}$ in ECI), aero/atmosphere states ($q$, $M$, $\rho$, $\alpha$, $\beta$), guidance internals ($\mathbf{a}_{\text{cmd,sat}}$, $t_{go}$, $\mathbf{ZEM}$), and the exact periodic update stream $(t_k, \mathbf{R}_{T,k}, \mathbf{V}_{T,k}, \beta_{T,k}, \mathbf{R}_{I,k}, \mathbf{V}_{I,k})$.
* **Header Metadata:** $m_0$, $m_{\text{dry}}$, $S_{\text{ref}}$, $T_{\max}$, $a_{\text{struct,max}}$, $q_{\text{aero,min}}$, thruster deadband, target $\beta_T$ (with explicit units), Earth constants ($\mu, R_E, J_2, \omega_E$), and guidance timing ($\Delta t_g, t_{go,\min}$).
* **Fallbacks When Internal Subsystems Aren't Exported:** If separate drag/lift vectors are unavailable, subtract $\mathbf{a}_{\text{thrust}}$ from $\mathbf{a}_{\text{nongrav}}$, project the remainder along $-\hat{\mathbf{V}}_{\text{rel}}$ to recover drag, and take the orthogonal component as lift. If $\mathbf{a}_{\text{cmd,sat}}$ is not logged, jointly tune $\tau$ and $N_{\text{ppn}}$ in Step 4 against the closed-loop trajectories.

### 5.3 Five-Step Multi-Flight Calibration Workflow

Fit the surrogate from the inside out—verifying environment and drag open-loop before closing the PPN guidance loop:

| Step | Goal | Multi-Flight Fitting Procedure | What to Extract / Verify |
| :--- | :--- | :--- | :--- |
| **1. Environment & Target $\beta$ Check** | Eliminate baseline drift | Evaluate your gravity, atmosphere, and $\beta$-target propagator across every calibration flight. | Confirm $\rho$, $M$, $q$, $\mathbf{a}_{\text{grav}}$, and target trajectory match Hi-Fi before fitting any vehicle parameters. |
| **2. Stacked Drag Polar, $I_{sp}$, & Open-Loop Replay** | Match speed & energy bleed | Concatenate $C_{D,\text{obs}}$, $C_{L,\text{obs}}$, $C_{D0}$, and throttle across **all calibration flights** and solve one stacked linear least-squares regression for $(p_{\text{on}}, k_{\text{induced}})$. Compute effective $I_{sp}$ from summed impulse divided by $g_0 \sum \Delta m$. Replay each flight open-loop with recorded Hi-Fi maneuver accel. | Stacking high-$q$ and low-$q$ flights breaks collinearity between $p_{\text{on}}$ and $k_{\text{induced}}$. Open-loop position and velocity errors should collapse by orders of magnitude. |
| **3. Actuator Envelope & Autopilot Lag Discovery** | Match turning authority & delay | Stack $C_{L,\text{obs}}$ across all calibration flights (especially high-$q$ hard turns) to extract the upper envelope $C_{L,\max}$. Fit a 1st-order filter $\dot{\mathbf{a}}_{\text{act}} = (\mathbf{a}_{\text{cmd,sat}} - \mathbf{a}_{\text{act}})/\tau$ across all flights against achieved maneuver acceleration. | Extract $C_{L,\max}$ and effective lag $\tau$. **Note:** You do not model the full autopilot—you *discover* $\tau$ from the logs, then keep the 1st-order lag state in 3-DOF to reproduce that delay (only drop the lag state if $\tau$ is negligible for your error budget). |
| **4. Multi-Flight Closed-Loop PPN Tuning** | Match macro curvature & timing | Lock in $(p_{\text{on}}, k_{\text{induced}}, I_{sp}, C_{L,\max}, \tau)$ and optimize $N_{\text{ppn}}$ by minimizing the aggregated (mean or worst-case) trajectory RMSE and intercept-time error across all $M$ calibration flights. | Calibrated $N_{\text{ppn}}$ that generalizes across engagement geometries rather than overfitting one run. |
| **5. Blind Holdout Validation & Refinement** | Verify generalization | Freeze all fitted scalars and evaluate on **2–3 untouched blind validation flights**. Inspect residual patterns across regimes. | If all calibration and blind flights meet the error budget, stop. If residuals cluster in one regime (e.g., low-$q$ lag or transonic drag), promote **only that scalar** to a 1D lookup table (e.g., $\tau(q)$ or $k_{\text{induced}}(M)$). |

---

## 6. Verification Plots & Success Criteria

A 3-DOF surrogate is not meant to replicate millisecond 6-DOF body oscillations; it is verified when it matches the **macro 3D trajectory, energy/speed history, propellant budget, and intercept timing** across both calibration and blind holdout flights. Always inspect three diagnostic views:

1. **3D ECI Ballistic-vs-Guided-vs-Hi-Fi View:** Overlay the Hi-Fi truth interceptor, the calibrated 3-DOF PPN track, the unbiased Hi-Fi target truth, the **unclipped per-window propagated target segments** (originating directly on each update marker with measurement snaps between windows), and the **dashed ballistic shadow branches** spawned from each update (clipped to $t_{\text{final}}$).
2. **Subsystem Calibration Diagnostics (2×2):**
   * *Open-Loop Replay Error* (position & velocity error before vs. after drag calibration).
   * *Effective $C_D$ Polar Fit* (Hi-Fi observed $C_D$ vs. 3-DOF calibrated polar).
   * *Autopilot Lag Identification* (Hi-Fi achieved maneuver accel vs. 1st-order $\tau$ fit).
   * *Dynamic-Pressure Turning Envelope* (Hi-Fi achieved aero lift vs. fitted $a_{\text{aero,max}}(q)$ ceiling).
3. **Closed-Loop PPN Telemetry Scorecard (2×2):**
   * *Closed-Loop Position & Velocity Difference vs. Hi-Fi* across the engagement.
   * *Aero-to-Thruster Handoff* (3-DOF vs. Hi-Fi lift and divert thrust split).
   * *Dynamic Pressure $q$ & Mass $m_I$* (confirming fuel-burn parity and dry-mass margin).
   * *PPN Convergence* ($\|\mathbf{ZEM}\|$ decay and predicted $t_{go}$).