# Aerodynamic Drag in the Trajectory Propagator
## Technical Speaker Notes, `ODE45` Deep Dive & Q&A Preparation

---

## Part 1: Slide-by-Slide Speaker Script

### Slide 1 — Aerodynamic Drag Trajectory Model
**Talk Track:**
> "My objective was to upgrade the aerodynamic drag model inside our 3-DOF ECI trajectory propagator by directly leveraging the available body-axis axial ($C_A$) and normal ($C_N$) force tables. Rather than using a simplified or constant drag coefficient, the propagator now queries the aerodynamic database at the instantaneous flow condition, projects the body-axis coefficients into the wind-axis drag direction, and feeds that acceleration directly into the numerical integrator alongside gravity."

---

### Slide 2 — Scope and Core Model Assumptions
**Talk Track:**
> "Before diving into the equations, here are the three core modeling boundaries. First, this is a 3-DOF point-mass formulation where gravity and aerodynamic drag are the only forces driving translation. Second, because we are not propagating 6-DOF attitude, each trajectory run uses a single effective angle of attack determined from an empirical loft lookup. Third, we assume zero sideslip and apply drag as the sole aerodynamic force—meaning we project the normal force's component onto the drag axis, but we do not apply a separate lift or side-force vector."

---

### Slide 3 — Propagator Architecture & ODE45 Loop
**Talk Track:**
> "Reading across the top, we supply initial ECI position $\mathbf{R}_0$, initial velocity $\mathbf{V}_0$, and the time span to MATLAB's `ode45`. Inside each step, `ode45` passes a trial time and 6-element state vector `[R; V]` into our dynamics function. That state splits into three parallel branches: the top branch, `Select V`, simply pulls velocity straight out of the state vector as $d\mathbf{R}/dt$; the middle and bottom branches evaluate gravity and drag accelerations and combine them at the summing junction to form $d\mathbf{V}/dt$. The Mux stacks both 3-vectors into a $6\times 1$ derivative and returns it to `ode45`."

---

### Slide 4 (New) — How ODE45 Advances the State
**Talk Track:**
> "A quick look under the hood at what `ode45` is actually doing with those trial states—and what 'Select V' means. First, `ode45` is an *explicit* forward-marching solver, not an implicit inversion or root-finder. Starting from the known state $\mathbf{y}_n$, it samples the derivative function at six intermediate trial states across the step to measure how the slope curves. It then takes a 5th-order weighted average of those slopes to march forward to $\mathbf{y}_{n+1}$, and compares that against a 4th-order estimate to decide whether to accept the step or shrink the step size. Second, 'Select V' is just bookkeeping for first-order form: `ode45` needs the time derivative of all six states. Because position's derivative *is* velocity—which is already sitting in entries 4 through 6 of the input vector—'Select V' simply copies `y(4:6)` into `dy(1:3)`."

---

### Slide 5 — Six-State Nonlinear State-Space Model
**Talk Track:**
> "Mathematically, this is an autonomous nonlinear 6-state system of the form $\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}; \mathbf{p})$. I've written it in $2\times 2$ block-matrix form so you can see the separation between linear kinematics and nonlinear dynamics. Each block is $3\times 3$: the identity matrix $\mathbf{I}_{3\times 3}$ in the upper-right is the exact matrix equivalent of the 'Select V' block—it maps velocity $\mathbf{V}$ directly into $\dot{\mathbf{R}}$. Because gravity and drag are nonlinear functions of $\mathbf{R}$ and $\mathbf{V}$, the bottom row of the linear operator is zero, and the accelerations enter on the right as a $3\times 1$ nonlinear forcing vector."

---

### Slide 6 — Atmosphere and Flow Quantities
**Talk Track:**
> "Inside the drag model, ECI position gives altitude $H(\mathbf{R})$, which our atmosphere interface maps to local density $\rho$, speed of sound $a_s$, and viscosity $\mu$. For velocity, we need motion relative to the air, not inertial space. Assuming a co-rotating atmosphere, we subtract $\boldsymbol{\Omega}_E \times \mathbf{R}$ from $\mathbf{V}$ to get $\mathbf{V}_{\text{rel}}$ and airspeed $U$. From there, Mach and Reynolds number locate our position in the aerodynamic tables, and dynamic pressure $q = \frac{1}{2}\rho U^2$ scales the final force."

---

### Slide 7 — One Effective Angle per Run
**Talk Track:**
> "Each run is labeled by a loft angle $\lambda_{\text{run}}$. Our lookup maps that loft angle to one effective angle of attack $\alpha^*$, held fixed throughout the run as Mach and Reynolds vary. One important caveat: this fitted $\alpha^*$ is an effective parameter tuned to reproduce reference drag behavior—it can absorb unmodeled effects and should not be interpreted as a direct measurement of the vehicle's physical attitude history."

---

### Slide 8 — Fixed Angle Selects One Mach Curve
**Talk Track:**
> "Here is how the table lookup works at a fixed effective angle—say, $5^\circ$. Each axial subtable represents one Reynolds breakpoint, with angle in column 1 and Mach breakpoints across the remaining columns. We interpolate between neighboring angle rows at every Mach column, collapsing each 2D Reynolds slice into a 1D Mach curve. As the trajectory evolves along $Q_1 \to Q_2 \to Q_3$, the solver moves across the Mach–Reynolds plane at that fixed angle."

---

### Slide 9 — Blending Two Reynolds Slices
**Talk Track:**
> "At any query $(M, Re)$, we bracket the current Reynolds number between its lower slice $Re_k$ and upper slice $Re_{k+1}$. We evaluate both slices' Mach curves at the same query Mach $M$—note that each slice can have its own independent Mach grid—and then linearly blend $C_k$ and $C_{k+1}$ using the Reynolds fraction $w$. For example, if $Re$ is 25% of the way from $Re_k$ to $Re_{k+1}$, the result is 75% of the lower slice plus 25% of the upper slice."

---

### Slide 10 — Body-Axis Data to ECI Drag Vector
**Talk Track:**
> "The tables return body-axis coefficients: positive axial force aft and positive normal force up. At zero sideslip, projecting both onto the wind-axis drag direction gives $C_D = C_A \cos\alpha^* + C_N \sin\alpha^*$. Notice that at nonzero $\alpha^*$, normal force contributes to drag—without introducing a separate lift acceleration. We then scale by dynamic pressure $q$ and the reference-area-to-mass ratio $S_{\text{ref}}/m$, and multiply by the negative air-relative unit vector $-\mathbf{V}_{\text{rel}}/U$. Because $\mathbf{V}_{\text{rel}}$ is already in ECI, $\mathbf{a}_{\text{drag}}$ adds directly to $\mathbf{a}_{\text{grav}}$. At $U = 0$, we guard against division by zero and return zero drag."

---

### Slide 11 — Key Aerodynamic & Model Checks
**Talk Track:**
> "Finally, two common aerodynamic sanity checks. First: does a nonzero angle of attack imply sideslip? No—angle of attack is longitudinal tilt $\alpha = \text{atan2}(w, u)$, while sideslip is lateral $\beta = \arcsin(v/U)$. Airflow can pitch in the longitudinal plane with $v = 0$. Second: should we scale $S_{\text{ref}}$ as the frontal silhouette changes with $\alpha$? No—$S_{\text{ref}}$ is the fixed normalization area used to generate the coefficient tables. Scaling it again would double-count geometric changes already baked into $C_A(\alpha)$ and $C_N(\alpha)$."

---

### Slide 12 — Questions & Discussion
**Talk Track:**
> "That covers the end-to-end formulation from ECI state-space integration to wind-axis drag projection. I'm happy to dive into the `ode45` numerics, interpolation tolerances, or any of the modeling assumptions."

---

## Part 2: Deep Dive — How `ODE45` Works Under the Hood

1. **Explicit Forward Marching (Dormand-Prince RK4(5)) — Not Inversion:**
   - `ode45` is an **explicit** Runge-Kutta method. Unlike implicit solvers (`ode15s`, `ode23s`) that solve nonlinear equations via Newton iteration/matrix inversion at each step, `ode45` marches strictly forward using a weighted average of sampled derivatives.
   - Using 7 stages with the **FSAL (First Same As Last)** property, it evaluates **6 new derivatives per accepted step** to produce both a 5th-order state advance $\mathbf{y}_{n+1}$ and an embedded 4th-order error check $\hat{\mathbf{y}}_{n+1}$.

2. **Adaptive Step-Size Control (`RelTol` and `AbsTol`):**
   - Local error estimate: $\mathbf{e} = \mathbf{y}_{n+1} - \hat{\mathbf{y}}_{n+1}$.
   - Accepted when $|e_i| \le \max(\text{RelTol}\cdot|y_i|, \text{AbsTol}_i)$ for all 6 states. Otherwise the step is rejected and $h$ is shrunk.
   - **ECI scaling note:** Since $|\mathbf{R}| \sim 10^6\text{–}10^7\text{ m}$ and $|\mathbf{V}| \sim 10^2\text{–}10^4\text{ m/s}$, tight `RelTol` (e.g., `1e-8`) or component-wise `AbsTol` keeps velocity accuracy sharp.

3. **Dense Output vs. Internal Steps:**
   - Requesting fixed output times `tspan = t0:dt:tf` does **not** force fixed internal steps; `ode45` takes adaptive steps and uses a 4th-order continuous interpolant to sample at `tspan`.

4. **Piecewise-Linear Table Breakpoints:**
   - Linear interpolation is $C^0$ with slope kinks at Mach/Reynolds breakpoints (especially transonic $M \approx 0.8\text{–}1.2$). `ode45` naturally shrinks $h$ across kinks and expands afterward.

---

## Part 3: Anticipated Technical Q&A

**Q1: Why did you use a 3-DOF drag-only model instead of 6-DOF with lift?**
> "Without attitude measurements or aerodynamic moment tables to propagate rotational dynamics, 3-DOF drag-only is the highest-fidelity model supported by the inputs. Projecting $C_A$ and $C_N$ onto wind-axis drag captures the induced-drag penalty of nonzero $\alpha^*$ without inventing an unknown 3D bank/roll direction for lift."

**Q2: Why subtract $\boldsymbol{\Omega}_E \times \mathbf{R}$ for air-relative velocity without adding Coriolis/centrifugal forces to $\dot{\mathbf{V}}$?**
> "Because we integrate in an inertial frame (ECI), where $\dot{\mathbf{V}} = \mathbf{a}_{\text{grav}} + \mathbf{a}_{\text{drag}}$ has zero fictitious forces. $\boldsymbol{\Omega}_E \times \mathbf{R}$ simply gives the local velocity of the co-rotating atmosphere in ECI coordinates."

**Q3: Doesn't fitting one constant $\alpha^*$ per loft run absorb other modeling errors?**
> "Yes—effective $\alpha^*$ is a lumped calibration parameter for drag. That is why calibration agreement on fitted runs should be reported separately from independent out-of-sample validation runs."

**Q4: What happens if a trajectory goes outside Mach or Reynolds table bounds?**
> "Extrapolation is disabled (`'none'`), and explicit range checks throw an error immediately rather than silently returning unphysical extrapolated drag values."

**Q5: What is the difference between `Select V` in the block diagram and the $\mathbf{I}_{3\times 3}$ block in the matrix equation?**
> "They are the exact same operation: `Select V` is the signal-flow view of extracting entries 4–6 of the state vector (`y(4:6)`) as $\dot{\mathbf{R}}$, and $\mathbf{I}_{3\times 3}$ is its algebraic matrix representation."

**Q6: What if airspeed hits $U = 0$?**
> "Before forming $\mathbf{V}_{\text{rel}}/U$, the drag function checks `if U == 0` and immediately returns zero drag acceleration, preventing any `0/0` NaN singularity."