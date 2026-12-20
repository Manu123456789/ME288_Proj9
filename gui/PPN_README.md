# 3-DOF Predictive Proportional Navigation (PPN) & Multi-Flight Hi-Fi Calibration Guide

Complete engineering blueprint and package reference for extending a **6-state ECI ballistic trajectory propagator** into a **3-layer Predictive Proportional Navigation (Zero-Effort Miss / ZEM)** engagement framework, calibrated against multiple higher-fidelity (Hi-Fi) flight runs.

Available in both **MATLAB** (`ppn_3dof_calibration_package.zip`, base MATLAB R2022b+, zero extra toolboxes) and **Python** (`ppn_3dof_calibration_package_python_v2.zip`, `numpy` / `scipy` / `matplotlib`).

---

## 1. Quick Start

### MATLAB
```matlab
% Set the extracted package folder as your Current Folder, then run:
run_calibration_pipeline
```

### Python
```bash
pip install -r requirements.txt
python run_calibration_pipeline.py
# Headless batch run saving PNG figures:
python run_calibration_pipeline.py --data data/synthetic_hifi_flight.npz --save-figs figs --no-show
```

*(The Python pipeline natively loads both `.npz` files and MATLAB `.mat` Hi-Fi exports via `scipy.io.loadmat`.)*

---

## 2. Package Map

| Layer / Role | MATLAB File | Python File | Responsibility |
| :--- | :--- | :--- | :--- |
| **Shared Config** | `default_ppn_opts.m` | `ppn_opts.py` | Single source of truth for WGS-84 constants, vehicle/actuator/PPN parameters, `ode45`/`RK45` tolerances, and pluggable physics handles (`gravity`, `atmos`, `drag`). |
| **Baseline 6-State Engine** | `propagate_traj.m` | `propagate_traj.py` | Preserves `[R, V, time, acc_grav, acc_drag]` window signature. Handles interceptor ballistic shadows, target $\beta$-propagation (`beta`), and Step-2 open-loop replay. |
| **Layer 2 — Discrete PPN** | `compute_ppn_zem.m` | `compute_ppn_zem.py` | Fast fixed-step RK4 joint 12-state zero-effort ballistic rollout for interceptor + $\beta$-target with fractional sub-step CPA refinement, `tgo_min` cutoff, and `VREL`/`LOS`/`FULL` projection. |
| **Layer 3 — 16-State Engine** | `propagate_ppn_window.m` | `propagate_ppn_window.py` | Integrates $[\mathbf{R}_I;\, \mathbf{V}_I;\, m_I;\, \mathbf{a}_{\text{act}};\, \mathbf{R}_T;\, \mathbf{V}_T]$ across discrete PPN ticks (no nested adaptive solver), modeling autopilot lag $\tau_{\text{ap}}$, $q$-dependent aero/thruster steering, live $S_{\text{ref}}/m(t)$, power-on drag reduction, induced drag, and CPA/burnout `Events`. |
| **Layer 1 — Outer Update Loop** | `run_ppn_engagement.m` | `run_ppn_engagement.py` | Walks through periodic sensor updates, converts ECEF feeds via `ecef2eci`, re-seeds target/interceptor states, stores unclipped per-window `target_segments`, spawns ballistic shadow branches, and stitches guided windows. |
| **Frame Boundary** | `ecef2eci.m` | `ecef2eci.py` | WGS-84 ECEF-to-ECI converter including the $\boldsymbol{\omega}_E \times \mathbf{R}_{\text{ECI}}$ transport velocity term ($\omega_E = 7.292115\times 10^{-5}\text{ rad/s}$). |
| **5-Step Calibrator** | `run_calibration_pipeline.m` | `run_calibration_pipeline.py` | Executes Steps 1–5 (environment check, drag/$I_{sp}$ fit & open-loop replay, $C_{L,\max}$ & $\tau_{\text{ap}}$ fit, closed-loop $N_{\text{ppn}}$ tuning, scorecard) and launches plots. |
| **3-Figure Visualizer** | `plot_calibration_diagnostics.m` | `plot_calibration_diagnostics.py` | Generates Fig 1 (3D ECI Hi-Fi vs. 3-DOF PPN vs. propagated target segments & ballistic branches), Fig 2 (Open-loop replay, $C_D$ polar, $\tau_{\text{ap}}$ fit, $a_{\text{aero,max}}(q)$ envelope), and Fig 3 (Closed-loop errors, aero/thruster split, fuel burn, ZEM/$t_{go}$). |
| **Synthetic Hi-Fi Generator** | `generate_synthetic_hifi_data.m` | `generate_synthetic_hifi_data.py` | Generates a 25 Hz synthetic Hi-Fi baseline flight (`data/synthetic_hifi_flight.mat` / `.npz`) with 2nd-order autopilot dynamics ($\omega_n=9\text{ rad/s}, \zeta=0.75$), explicit $\alpha(t)$ solving, and body-to-wind drag projection. |

---

## 3. Three-Layer PPN Architecture

1. **Layer 1 — Outer Update Loop (`run_ppn_engagement`):**
   * Isolates all discrete jumps at sensor update timestamps $t_k$: optional `ecef2eci` conversion, target state $(\mathbf{R}_T, \mathbf{V}_T, \beta_T)$ resets, and optional interceptor navigation resets $(\mathbf{R}_I, \mathbf{V}_I)$ while keeping mass $m_I$ continuous.
   * Spawns a ballistic shadow branch via `propagate_traj` from every update epoch to visualize how each update and guided turn shifts the vehicle off its unguided trajectory.
   * Preserves each window's full unclipped target segment (`target_segments`) starting directly on its update measurement so plots accurately show measurement snaps between windows.
2. **Layer 2 — Discrete PPN / ZEM Guidance (`compute_ppn_zem`):**
   * Executes **outside** `ode45`/`solve_ivp` at a fixed discrete guidance rate (`dt_guidance`, e.g., 5 Hz) so no nested adaptive solver ever runs.
   * Runs a fast fixed-step RK4 joint 12-state zero-effort ballistic rollout for both interceptor (power-off drag at current mass $m_I$) and target ($\beta_T$ drag) until predicted Closest Point of Approach ($\mathbf{r}\cdot\mathbf{v} = 0$, rising), then refines exact $t_{go}$ with a fractional RK4 sub-step:
     $$\mathbf{ZEM}(t) = \mathbf{R}_{T,\text{pred}}(t + t_{go}) - \mathbf{R}_{I,\text{bal}}(t + t_{go}), \qquad \mathbf{a}_{\text{cmd}} = \frac{N_{\text{ppn}}}{t_{go}^2}\,\mathbf{ZEM}_{\perp}$$
   * Cuts off commands below `tgo_min` to prevent $1/t_{go}^2$ terminal singularity. Gravity curvature, interceptor drag, and target $\beta$-deceleration are automatically baked into $\mathbf{ZEM}$.
3. **Layer 3 — Continuous 16-State Dynamics (`propagate_ppn_window`):**
   * Integrates $\mathbf{y} = [\mathbf{R}_I;\; \mathbf{V}_I;\; m_I;\; \mathbf{a}_{\text{act}};\; \mathbf{R}_T;\; \mathbf{V}_T] \in \mathbb{R}^{16}$ with `RelTol = 1e-9` and state-scaled `AbsTol`.
   * **Decoupled Steering & Actuation:** Caps $\mathbf{a}_{\text{cmd}}$ by $a_{\max}(q) = \min(a_{\text{struct,max}},\; a_{\text{aero,max}}(q) + T_{\max}/m_I)$, lags it through $\dot{\mathbf{a}}_{\text{act}} = (\mathbf{a}_{\text{cmd,sat}} - \mathbf{a}_{\text{act}})/\tau_{\text{ap}}$, and allocates achieved acceleration to aerodynamic lift first (strictly orthogonal to $\mathbf{V}_{\text{rel}}$, zero fuel burn) while handing residual acceleration above `thr_deadband` (or all authority in thin air) to divert thrust ($\dot{m}_I = -\|\mathbf{T}\|/(I_{sp}\, g_0)$).
   * **Coupled Energy Bleed:** Evaluates interceptor drag using live $S_{\text{ref}}/m_I(t)$ (replacing any cached fixed `K_norm`), adds maneuver-induced drag $\Delta C_D = k_{\text{induced}} C_L^2$, and applies power-on base-drag reduction $C_{D0}(1 - \text{throttle}\cdot p_{\text{on}})$.
   * **Clean `Events` Switching:** Uses solver `Events` for CPA, fuel exhaustion ($m_I \le m_{\text{dry}}$), and ground impacts—no hard `if` cliffs inside the ODE function. Telemetry accelerations are evaluated in a post-pass on accepted timestamps only.

---

## 4. Multi-Flight Calibration Strategy (Why One Flight Isn't Enough)

A single Hi-Fi flight is ideal for debugging your code and confirming end-to-end execution, but calibrating all six surrogate parameters (`power_on_drag_frac`, `k_induced`, `Isp`, `CL_max`, `tau_ap`, `N_ppn`) on a single trajectory exposes the model to four system-identification pitfalls:

1. **Parameter Confounding (Drag Collinearity):** If thrusters fire simultaneously with high aerodynamic lift in one flight, linear least squares cannot cleanly separate induced drag (`k_induced`) from power-on base-drag reduction (`power_on_drag_frac`). Multiple pairs will fit that single flight equally well and diverge elsewhere.
2. **Uncensored Actuation Ceilings:** Extracting `CL_max` from one run only reflects the highest $C_L$ that run *demanded*. If the vehicle never saturated aerodynamic lift, you will underestimate its true turning envelope.
3. **Regime Lock-In:** One trajectory cuts through a narrow slice of Mach, altitude, and dynamic pressure $q$. Induced-drag factors vary with Mach, and aerodynamic autopilot lag slows as $q$ drops.
4. **Overfitting `N_ppn`:** Optimizing `N_ppn` on a single engagement lets it absorb quirks specific to that geometry or sensor bias rather than capturing the true guidance gain.

### Recommended Flight Matrix (3–5 Calibration + 2–3 Blind Holdouts)

Because this is a physics-based **gray-box** surrogate with only ~6 scalar knobs (not a black-box neural network), you do not need a massive dataset. Aim for **3–5 diverse calibration flights** plus **2–3 untouched blind validation flights**:

| Flight Role | Scenario Design | Primary Parameters Isolated |
| :--- | :--- | :--- |
| **Cal 1 — Nominal** | Typical engagement spanning both aero and thruster regimes | Baseline sanity check & `N_ppn` |
| **Cal 2 — High-$q$ Hard Turn** | Lower altitude, large off-axis target (heavy aero lift, minimal thrust) | `CL_max`, `k_induced`, aero `tau_ap` |
| **Cal 3 — Low-$q$ Thruster Divert** | High altitude / thin air, strong divert burn | `Isp`, `power_on_drag_frac` |
| **Cal 4 — Stress / Late Update** | Large late target jump or high crossing speed | Saturation transitions & `N_ppn` |
| **Val 1–3 — Blind Holdouts** | Unseen loft angles, crossing geometries, and update cadences | True generalization check (never used during fitting) |

---

## 5. Required Hi-Fi Export Schema (Per Flight)

Export each Hi-Fi flight as a single time-aligned `.mat` or `.npz` file in **SI units** and the **same ECI frame**, sampled at **20–50 Hz** so thruster pulses and autopilot rise times are resolved.

### Time-Series Telemetry

| Signal(s) | Units / Shape | Used In |
| :--- | :--- | :--- |
| `t` | s ($N \times 1$) | Master clock for interpolation, replay, and intercept-time matching |
| `R_I`, `V_I` | m, m/s ($N \times 3$) | Truth interceptor state for Step 2 open-loop replay and Steps 4–5 scoring |
| `m_I` | kg ($N \times 1$) | Live $S_{\text{ref}}/m(t)$ and Step 2 propellant-burn / $I_{sp}$ extraction |
| `R_T`, `V_T` | m, m/s ($N \times 3$) | Step 1 target $\beta$-propagator check and Step 5 truth miss-distance check |
| `rho`, `qbar`, `Mach`, `A_grav_ECI` | kg/m³, Pa, –, m/s² | Step 1 environment parity check and Step 2 $C_D$/$C_L$ nondimensionalization |
| `A_drag_ECI`, `A_lift_ECI`, `A_thrust_ECI` | m/s² ($N \times 3$) | Step 2 `k_induced` & `power_on_drag_frac` fit, open-loop replay, Step 3 `CL_max` |
| `T_mag`, `throttle` | N, 0–1 ($N \times 1$) | Step 2 effective $I_{sp}$ and power-on drag regression |
| `a_cmd_sat_ECI` | m/s² ($N \times 3$) | Step 3 1st-order autopilot lag (`tau_ap`) fit against achieved `A_lift + A_thrust` |
| `ZEM_ECI`, `t_go` *(optional)* | m ($N \times 3$), s ($N \times 1$) | Fig 3 diagnostic overlay comparing Hi-Fi vs. 3-DOF PPN convergence |

### Update Stream (`updates`) & Scalar Metadata (`meta`)
* **`updates`:** `t` ($K\times 1$), `frame` (`'ECI'` or `'ECEF'`), `R_T` ($K\times 3$), `V_T` ($K\times 3$), `beta_T` ($K\times 1$), `hasObjUpdate` ($K\times 1$), `R_I` ($K\times 3$), `V_I` ($K\times 3$).
  * **$\beta_T$ unit check:** Expects mass-based $\beta_T = m_T / (C_{D,T} S_{\text{ref},T})$ in $\text{kg/m}^2$. If your Hi-Fi stream exports weight-based $\beta_T$ in $\text{N/m}^2$, divide by $g_0 = 9.80665$ on ingest.
* **`meta`:** `m0`, `m_dry`, `S_ref`, `T_max`, `a_struct_max`, `q_aero_min`, `thr_deadband`, `beta_T_true`, `dt_guidance`, `tgo_min`, and Earth constants ($\mu, R_E, J_2, \omega_E$).

### Fallbacks When Internal Subsystems Aren't Exported
If your Hi-Fi sim only outputs `R_I`, `V_I`, `m_I`, `R_T`, `V_T`, total non-gravitational acceleration `A_I_nongrav`, and thrust (`T_vec_ECI` or `thruster_on`):
* **Missing force breakdown:** Subtract `A_thrust_ECI` from `A_I_nongrav`, project the remainder along $-\hat{\mathbf{V}}_{\text{rel}}$ to recover `A_drag_ECI`, and take the orthogonal component as `A_lift_ECI`.
* **Missing `a_cmd_sat_ECI`:** Run Steps 1 and 2 normally, then jointly optimize `tau_ap` and `N_ppn` in Step 4 against the closed-loop trajectories (expect slightly higher parameter coupling than open-loop lag identification).

---

## 6. Five-Step Multi-Flight Calibration & Fitting Workflow

Fit the surrogate from the inside out—verifying environment and drag open-loop before closing the PPN guidance loop.

### Step 1 — Environment & Target $\beta$ Sanity Check (Per Flight)
Evaluate your 3-DOF atmosphere, gravity, and `propagate_traj` target $\beta$-model on every calibration flight. Confirm density, dynamic pressure, gravity, and target position match the Hi-Fi logs before fitting any vehicle parameters (never let drag or guidance absorb an atmosphere or Earth-rotation mismatch).

### Step 2 — Stacked Drag Polar, Effective $I_{sp}$, & Open-Loop Replay
1. **Stack across all calibration flights:** Compute observed $C_D$ and $C_L$ at every valid sample ($q S_{\text{ref}}/m > 10^{-3}$) across all calibration flights, concatenate `CD_obs`, `CL_obs`, baseline power-off `CD0`, and `throttle`, and solve one stacked linear least-squares problem:
   $$C_{D,\text{obs}} - C_{D0} = \begin{bmatrix} -C_{D0}\cdot\text{throttle} & C_{L,\text{obs}}^2 \end{bmatrix} \begin{bmatrix} p_{\text{on}} \\ k_{\text{induced}} \end{bmatrix}$$
   Stacking a high-$q$ turning flight with a low-$q$ thruster flight breaks collinearity between `power_on_drag_frac` ($p_{\text{on}}$) and `k_induced`.
2. **Extract effective $I_{sp}$:** Sum total impulse $\sum_i \int T_{\text{mag},i}\, dt$ divided by $g_0 \sum_i (m_{0,i} - m_{\text{end},i})$ across all flights that burn propellant.
3. **Open-loop replay check:** Feed each flight's recorded Hi-Fi maneuver acceleration (`A_lift_ECI + A_thrust_ECI`) and mass into `propagate_traj` with the fitted drag polar. Position and velocity errors should collapse by orders of magnitude (in the synthetic benchmark: from ~3,119 m / 125 m/s uncalibrated down to < 2 m / 0.1 m/s calibrated).

### Step 3 — Actuator Ceiling (`CL_max`) & Autopilot Lag (`tau_ap`)
1. **Turning envelope:** Stack `CL_obs` across all calibration flights (especially high-$q$ hard-turn cases) and extract `CL_max` from the upper envelope (e.g., 99th percentile during active turns).
2. **Discovering autopilot lag from logs:** Simulate a 1st-order filter $\dot{\mathbf{a}}_{\text{act}} = (\mathbf{a}_{\text{cmd,sat}} - \mathbf{a}_{\text{act}})/\tau_{\text{ap}}$ across each calibration flight and minimize the combined mean squared error against Hi-Fi achieved maneuver acceleration (`A_lift_ECI + A_thrust_ECI`).
   * **Note on modeling autopilot lag:** You do **not** need to model the full higher-order autopilot—you *discover* its effective time constant $\tau_{\text{ap}}$ from the Hi-Fi logs. However, you still retain that single 1st-order lag state inside the 3-DOF propagator so the closed-loop model reproduces the real airframe's delay after updates. Only drop the lag state (applying saturated commands instantaneously) if the logs confirm $\tau_{\text{ap}}$ is negligible for your trajectory error budget.

### Step 4 — Multi-Flight Closed-Loop PPN Tuning (`N_ppn`)
Lock in `k_induced`, `power_on_drag_frac`, `Isp`, `CL_max`, and `tau_ap`, then run a bounded optimization over `N_ppn` (with ballistic shadow branches disabled for speed) minimizing the aggregated cost across all $M$ calibration flights:

$$J(N_{\text{ppn}}) = \frac{1}{M}\sum_{j=1}^{M} \Big(\text{RMSE}\big(\mathbf{R}_{I,\text{3DOF}}^{(j)} - \mathbf{R}_{I,\text{HiFi}}^{(j)}\big) + w_t\,\big|t_{\text{end,3DOF}}^{(j)} - t_{\text{end,HiFi}}^{(j)}\big|\Big)$$

*(Use $\max_j$ instead of the mean if you want minimax worst-case guarantees across regimes.)*

### Step 5 — Blind Holdout Validation & Residual-Driven Refinement
Freeze all fitted scalars and evaluate the 3-DOF PPN model on your **2–3 untouched blind validation flights**, scoring:
* Max and RMS 3D position difference vs. Hi-Fi truth
* Final velocity / energy-bleed error
* Intercept time difference ($\Delta t_{\text{end}}$) and truth miss distance
* Total propellant burned ($\Delta m$)

**When to stop vs. when to add complexity:** If one scalar set keeps all calibration and blind validation flights inside your error budget, stop—the surrogate is done. If residuals cluster systematically in one regime (for example, low-$q$ flights lag noticeably more than high-$q$ flights, or supersonic induced drag differs from transonic), promote **only that specific scalar** into a 1D lookup table (such as `tau_ap(q)` or `k_induced(Mach)`) rather than adding rotational states.

---

## 7. Integrating Your Existing `Gravity`, `Atmos`, and `Drag` Models

Neither `propagate_traj` nor `propagate_ppn_window` needs to be edited—override the physics function handles in your driver/calibration script:

### MATLAB Hook
```matlab
opts = default_ppn_opts();
opts.gravityFcn = @(R, o) Gravity(R);
opts.atmosFcn   = @(H) Atmos(H);
opts.dragFcn    = @(R, V, m, t, throttle, CL_used, o) ...
    wrapExistingDrag(R, V, m, t, throttle, CL_used, o);

function [a_drag, CD_eff] = wrapExistingDrag(R, V, m, t, throttle, CL_used, o)
    [~, aero] = Drag(R, V, t); % Existing CA/CN table & loft-angle Drag function
    if isempty(aero)
        a_drag = zeros(3, 1); CD_eff = 0; return;
    end
    CD_eff = max(0.05, aero.CD * (1 - throttle * o.powerOnDragFrac) ...
                       + o.k_induced * CL_used^2);
    V_rel  = V - cross(o.omegaE, R);
    a_drag = -aero.qbar * (o.S_ref / m) * CD_eff * (V_rel / norm(V_rel));
end
```

### Python Hook
```python
import numpy as np
from ppn_opts import PPNOpts

def my_drag(R, V, m, t, throttle, cl_used, opts):
    q, V_rel, U, M, H, rho, a_s = opts.air_fcn(R, V, opts)
    cd0 = my_aero_table_lookup(M, H)
    cd_eff = max(0.05, cd0 * (1.0 - throttle * opts.power_on_drag_frac)
                       + opts.k_induced * cl_used**2)
    a_drag = -q * (opts.S_ref / m) * cd_eff * (V_rel / U) if U > 1e-6 else np.zeros(3)
    return a_drag, cd_eff

opts = PPNOpts(gravity_fcn=my_gravity, atmos_fcn=my_atmos, drag_fcn=my_drag)
```
