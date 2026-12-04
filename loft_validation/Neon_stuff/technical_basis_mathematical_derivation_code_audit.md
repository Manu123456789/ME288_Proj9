# Technical Basis, Mathematical Derivation & Accuracy Verification
## 3-DOF ECI Trajectory Propagator with Tabular Aerodynamic Drag

---

## 1. Reference Frames & Coordinate Conventions

The propagator operates across three coordinate frames, minimizing frame-transformation overhead by resolving the final drag acceleration directly in ECI:

1. **Earth-Centered Inertial (ECI):**
   - Origin at Earth's center of mass; axes fixed relative to inertial space (typically J2000/EME2000, with $+Z$ along Earth's spin axis).
   - State vectors $\mathbf{R} = [R_x, R_y, R_z]^T\;\text{(m)}$ and $\mathbf{V} = [V_x, V_y, V_z]^T\;\text{(m/s)}$ are expressed in ECI.
   - **Why ECI?** Newton's second law applies directly ($\mathbf{F} = m\ddot{\mathbf{R}}$) without requiring Coriolis ($-2\boldsymbol{\Omega}_E \times \mathbf{V}_{\text{ECEF}}$) or centrifugal ($-\boldsymbol{\Omega}_E \times (\boldsymbol{\Omega}_E \times \mathbf{R})$) pseudo-accelerations.

2. **Body-Axis Frame (Aerodynamic Database Convention):**
   - Used by the stored aerodynamic tables ($C_A$, $C_N$, $C_Y$).
   - **Sign convention (verified from `Drag_Fourier.m`):**
     - Positive Axial Force ($+A$, $C_A$): **aft** (tailward, opposing forward body axis).
     - Positive Normal Force ($+N$, $C_N$): **up** (perpendicular to longitudinal axis in the pitch plane).
     - Positive Side Force ($+Y$, $C_Y$): **right** (zero in this zero-sideslip study).

3. **Wind-Axis Frame:**
   - Aligned with the air-relative velocity vector $\mathbf{V}_{\text{rel}}$.
   - Drag ($D$) acts strictly opposite to $\mathbf{V}_{\text{rel}}$ (along $-\hat{\mathbf{u}}_{\text{rel}}$).

---

## 2. State-Space Derivation

### 2.1 Governing Second-Order Equations of Motion
For a point mass $m$ translating under gravitational acceleration $\mathbf{a}_{\text{grav}}(\mathbf{R})$ and aerodynamic drag acceleration $\mathbf{a}_{\text{drag}}(\mathbf{R}, \mathbf{V})$ in an inertial frame:
$$\ddot{\mathbf{R}} = \mathbf{a}_{\text{grav}}(\mathbf{R}) + \mathbf{a}_{\text{drag}}(\mathbf{R}, \mathbf{V})$$

### 2.2 Reduction to First-Order Six-State Form
To integrate with an explicit first-order ODE solver (`ode45`), define the 6-element state vector $\mathbf{x} \in \mathbb{R}^6$:
$$\mathbf{x}(t) = \begin{bmatrix} \mathbf{R}(t) \\ \mathbf{V}(t) \end{bmatrix} = \begin{bmatrix} R_x & R_y & R_z & V_x & V_y & V_z \end{bmatrix}^T$$

Differentiating with respect to time yields the **autonomous nonlinear state-space model** $\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}; \mathbf{p})$:
$$\frac{d}{dt} \begin{bmatrix} \mathbf{R} \\ \mathbf{V} \end{bmatrix} = \begin{bmatrix} \mathbf{0}_{3\times 3} & \mathbf{I}_{3\times 3} \\ \mathbf{0}_{3\times 3} & \mathbf{0}_{3\times 3} \end{bmatrix} \begin{bmatrix} \mathbf{R} \\ \mathbf{V} \end{bmatrix} + \begin{bmatrix} \mathbf{0}_{3\times 1} \\ \mathbf{a}_{\text{grav}}(\mathbf{R}) + \mathbf{a}_{\text{drag}}(\mathbf{R}, \mathbf{V}) \end{bmatrix}$$

Expanding the block multiplication:
- **Kinematics (rows 1–3, "Select V"):** $\dot{\mathbf{R}} = \mathbf{0}_{3\times 3}\mathbf{R} + \mathbf{I}_{3\times 3}\mathbf{V} + \mathbf{0}_{3\times 1} = \mathbf{V}$. In code, this simply extracts entries 4–6 of the trial state vector (`y(4:6)`) and places them into entries 1–3 of the state derivative (`dy(1:3)`).
- **Dynamics (rows 4–6):** $\dot{\mathbf{V}} = \mathbf{a}_{\text{grav}}(\mathbf{R}) + \mathbf{a}_{\text{drag}}(\mathbf{R}, \mathbf{V})$.

*(Note: If the optional time-varying Fourier angle $\alpha(t)$ is enabled, the system becomes non-autonomous: $\dot{\mathbf{x}} = \mathbf{f}(t, \mathbf{x}; \mathbf{p})$.)*

### 2.3 Explicit Forward Marching (`ode45`) — Not Inversion
Because `ode45` is an **explicit** Dormand-Prince RK4(5) solver, it does **not** perform a matrix inversion or nonlinear root-find to solve for the next state (which is what *implicit* solvers like `ode15s` do). Instead, from the known state $\mathbf{y}_n$ at $t_n$:
1. **Sample slopes:** It evaluates $\mathbf{f}(t, \mathbf{y})$ at 6 intermediate trial states $(t_n + c_i h,\; \mathbf{y}_n + h \sum_{j<i} a_{ij} \mathbf{k}_j)$ across the step $h$.
2. **Weighted forward step:** It forms a 5th-order weighted average of those slopes to advance directly forward: $\mathbf{y}_{n+1} = \mathbf{y}_n + h \sum_{i=1}^{6} b_i \mathbf{k}_i$.
3. **Adaptive error control:** It compares $\mathbf{y}_{n+1}$ against an embedded 4th-order estimate $\hat{\mathbf{y}}_{n+1}$. If $\|\mathbf{y}_{n+1} - \hat{\mathbf{y}}_{n+1}\|$ exceeds `RelTol`/`AbsTol`, it rejects the step and shrinks $h$; otherwise it accepts $\mathbf{y}_{n+1}$ and advances.

### 2.4 Note on Linearization (For Reference Only)
Pure trajectory propagation integrates $\mathbf{f}(\mathbf{x}; \mathbf{p})$ directly. If covariance propagation or an EKF is ever required, the local linearized state matrix is the $6\times 6$ Jacobian:
$$\mathbf{A}(t) = \left.\frac{\partial \mathbf{f}}{\partial \mathbf{x}}\right|_{\mathbf{x}_{\text{nom}}} = \begin{bmatrix} \mathbf{0}_{3\times 3} & \mathbf{I}_{3\times 3} \\ \frac{\partial \mathbf{a}_{\text{grav}}}{\partial \mathbf{R}} + \frac{\partial \mathbf{a}_{\text{drag}}}{\partial \mathbf{R}} & \frac{\partial \mathbf{a}_{\text{drag}}}{\partial \mathbf{V}} \end{bmatrix}$$

---

## 3. Atmospheric & Aerodynamic Closure Equations

To evaluate $\mathbf{a}_{\text{drag}}(\mathbf{R}, \mathbf{V})$ at any trial state, five algebraic stages close the system:

### 3.1 Co-Rotating Atmosphere & Airspeed
Assuming zero winds relative to the rotating Earth, the atmospheric velocity at inertial position $\mathbf{R}$ is:
$$\mathbf{V}_{\text{atm}} = \boldsymbol{\Omega}_E \times \mathbf{R}, \qquad \boldsymbol{\Omega}_E = [0,\; 0,\; \omega_E]^T$$
The air-relative velocity vector in ECI and scalar airspeed are:
$$\mathbf{V}_{\text{rel}} = \mathbf{V} - \mathbf{V}_{\text{atm}}, \qquad U = \|\mathbf{V}_{\text{rel}}\|_2$$

### 3.2 Atmospheric Properties & Dimensionless Numbers
From altitude $H = \text{Altitude}(\mathbf{R})$, the atmosphere model returns density $\rho(H)$, sound speed $a_s(H) = \sqrt{\gamma R_{\text{gas}} T(H)}$, and dynamic viscosity $\mu(H)$:
$$M = \frac{U}{a_s}, \qquad Re = \frac{\rho U L_{\text{ref}}}{\mu}, \qquad q = \frac{1}{2}\rho U^2$$

### 3.3 Sequential Linear Interpolation (Loft-Lookup Fixed-$\alpha^*$ Mode)
For a run assigned a fixed effective angle $\alpha^* = A(\lambda_{\text{run}})$ via the empirical loft-angle lookup:
1. **Angle Slice:** For each Reynolds slice $k$ and each Mach column $M_j$, if $\alpha_i \le \alpha^* \le \alpha_{i+1}$:
   $$s = \frac{\alpha^* - \alpha_i}{\alpha_{i+1} - \alpha_i}, \qquad c_k(M_j) = (1 - s) C_{i,j}^{(k)} + s C_{i+1,j}^{(k)}$$
2. **Mach Interpolation (within bracketing slices $k$ and $k+1$):** For $M_j \le M \le M_{j+1}$ on slice $k$:
   $$u = \frac{M - M_j}{M_{j+1} - M_j}, \qquad C_k = (1 - u) c_k(M_j) + u c_k(M_{j+1})$$
   (Evaluated independently on slice $k+1$ using its own Mach grid to obtain $C_{k+1}$.)
3. **Reynolds Blending (between bracketing slices):** For $Re_k \le Re \le Re_{k+1}$:
   $$w = \frac{Re - Re_k}{Re_{k+1} - Re_k}, \qquad C = (1 - w) C_k + w C_{k+1}$$

### 3.4 Body-to-Wind Projection at Zero Sideslip ($\beta = 0$)
For an airflow tilted by angle of attack $\alpha^*$ in the longitudinal plane (with lateral velocity $v = 0 \implies \beta = \arcsin(v/U) = 0$), rotating body-axis forces $(A\text{ aft}, N\text{ up})$ into wind-axis drag ($D\text{ opposing }\mathbf{V}_{\text{rel}}$) and lift ($L\text{ perpendicular to }\mathbf{V}_{\text{rel}}$) gives:
$$\begin{bmatrix} C_D \\ C_L \end{bmatrix} = \begin{bmatrix} \cos\alpha^* & \sin\alpha^* \\ -\sin\alpha^* & \cos\alpha^* \end{bmatrix} \begin{bmatrix} C_A \\ C_N \end{bmatrix}$$
Retaining only the drag component:
$$C_D = C_A \cos\alpha^* + C_N \sin\alpha^*$$

### 3.5 ECI Drag Acceleration Vector
Using the inverse ballistic factor $K_{\text{norm}} = S_{\text{ref}} / m\;\text{(m}^2\text{/kg)}$:
$$\mathbf{a}_{\text{drag}}(\mathbf{R}, \mathbf{V}) = \begin{cases} -q \left(\dfrac{S_{\text{ref}}}{m}\right) C_D \dfrac{\mathbf{V}_{\text{rel}}}{U}, & U > 0 \\ \mathbf{0}_{3\times 1}, & U = 0 \end{cases}$$

**Dimensional Check:**
$$[q]\left[\frac{S_{\text{ref}}}{m}\right][C_D]\left[\frac{\mathbf{V}_{\text{rel}}}{U}\right] = \left(\frac{\text{N}}{\text{m}^2}\right)\left(\frac{\text{m}^2}{\text{kg}}\right)(1)(1) = \frac{\text{N}}{\text{kg}} = \frac{\text{m}}{\text{s}^2} \quad \checkmark$$

---

## 4. Technical Accuracy Audit & Status

### 4.1 Verified Accurate & Resolved
- **ECI Kinematics & Drag Direction:** Subtracting $\boldsymbol{\Omega}_E \times \mathbf{R}$ to form $\mathbf{V}_{\text{rel}}$ and pointing drag along $-\mathbf{V}_{\text{rel}}/U$ is physically exact for a co-rotating atmosphere in ECI.
- **Body-to-Wind Sign Convention:** With $C_A$ positive aft and $C_N$ positive up, $C_D = C_A \cos\alpha + C_N \sin\alpha$ and $C_L = C_N \cos\alpha - C_A \sin\alpha$ are mathematically exact.
- **Fixed Reference Area $S_{\text{ref}}$:** Keeping $K_{\text{norm}} = S_{\text{ref}}/m$ constant is correct whenever the database coefficients are normalized by a fixed $S_{\text{ref}}$; scaling by $\cos\alpha$ or projected frontal area would double-count angle dependence.
- **Numerical Safety:** Guarding `U == 0` prevents `NaN` singularities; using `'none'` extrapolation prevents silent out-of-envelope errors.
- **Reynolds Callback (Resolved):** Implemented and active in the current build.
- **Loft-Driven $\alpha^*$ Lookup (Resolved):** Active lookup replaces the legacy default-zero setting and persistent cache switching issue.

### 4.2 Remaining Items to Verify Before Production Runs
1. **Earth Rotation Rate Precision (`cfg.omegaEarth`):**
   - Currently `[0, 0, 7e-5]` rad/s.
   - Standard WGS-84 value is $\omega_E = 7.2921159 \times 10^{-5}\;\text{rad/s}$ (~4.2% higher, shifting equatorial atmospheric speed by ~19 m/s). **Action:** Update to `[0, 0, 7.2921159e-5]` and check trajectory accuracy impact.
2. **Normal Table (`CN_table`) Reynolds Indexing:**
   - The slides state that $C_N$ depends only on $(M, \alpha)$, whereas the shared table reader checks `Re >= reGrid(1) && Re <= reGrid(end)`.
   - **Action:** Verify whether `CN_table` spans multiple Reynolds slices or uses a single slice; if single-slice, ensure the reader bypasses Reynolds range enforcement for 2D $(M, \alpha)$ tables.
3. **Document Run Configuration Alongside Results:**
   - Record exact `ode45` tolerances (`RelTol`, `AbsTol`, `MaxStep`), gravity model order (point-mass vs. $J_2$), atmosphere model, and baseline vs. updated comparisons on both a calibration case and an independent validation case.