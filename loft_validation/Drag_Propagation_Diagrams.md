# Drag estimation in the trajectory propagator

At each solver stage, the dynamics function evaluates gravity and drag at the same trial state. The aerodynamic tables supply body-axis coefficients. The angle of attack determines their wind-axis drag component, and the air-relative velocity supplies the direction of the drag acceleration in Earth-centered inertial (ECI) coordinates.

The six sections correspond to the six PDF pages. The ODE45 caller and gravity branch follow the system sketch. The drag branch follows the supplied `Drag_Fourier.m`, whose primary function is declared as `Drag(R,V,t)`.

## 1. The trajectory propagator

```mermaid
flowchart LR
    I["Initial ECI position, velocity and time span"] --> S["ODE45"]
    S --> O["Output times and ECI state history"]
    S -->|"stage position R"| G["Gravity model"]
    S -->|"stage R, V and t"| D["Drag subsystem"]
    G -->|"gravity acceleration"| F["Assemble the six state derivatives"]
    D -->|"drag acceleration"| F
    S -->|"stage velocity V"| F
    F -->|"state derivative ẏ"| S
```

Write the six-component state as two three-component vectors. The position derivative is the current stage velocity, and the velocity derivative is the vector sum of the two ECI accelerations.

$$
\mathbf y=\begin{bmatrix}\mathbf R\\\mathbf V\end{bmatrix},
\qquad
\mathbf a_{\rm tot}=\mathbf a_{\rm grav}+\mathbf a_{\rm drag},
\qquad
\dot{\mathbf y}=f(t,\mathbf y)=
\begin{bmatrix}\dot{\mathbf R}\\\dot{\mathbf V}\end{bmatrix}=
\begin{bmatrix}\mathbf V\\\mathbf a_{\rm tot}\end{bmatrix}.
$$

**Reading the sketch.** Position $\mathbf R$ goes to gravity and drag. Drag also uses $\mathbf V$ and, when the angle is time-dependent, the stage time $t$. The summing junction adds accelerations in m/s². The separate velocity branch supplies the three position rates in m/s. The dynamics function returns these six rates to ODE45. Only the integrator advances the state.

**Reading the output.** The trajectory history contains positions and velocities at the returned times. A trial state used inside the integrator can fall between two requested output times. [MathWorks, ODE45](https://www.mathworks.com/help/matlab/ref/ode45.html)

## 2. Inside one ODE45 step

```mermaid
flowchart LR
    I["Last accepted state and signed step h"] --> S["Evaluate stage derivatives"]
    S --> P["Fourth- and fifth-order endpoints"]
    P --> E["Test local error against tolerances"]
    E -->|"pass"| A["Accept the new state"]
    E -->|"retry from the same state with smaller step magnitude"| S
```

**One internal stage.** Let $(t_n,\mathbf y_n)$ be the last accepted point and $h$ the signed trial step. An explicit Runge–Kutta method forms a trial time and state using the slopes already computed for that step. With $\mathbf k_j$ defined as a derivative, the factor $h$ appears separately.

$$
t_j^*=t_n+c_jh,\qquad
\mathbf y_j^*=\mathbf y_n+h\sum_{\ell<j}a_{j\ell}\mathbf k_\ell,\qquad
\mathbf k_j=f(t_j^*,\mathbf y_j^*).
$$

The coefficients $a_{j\ell}$ and $c_j$ belong to the integration method. Each evaluation of $f$ calls the gravity and drag branches from page 1 using this stage’s state. A configured angle schedule also receives this stage’s time.

**Accepting a step.** MATLAB’s ODE45 uses the Dormand–Prince embedded Runge–Kutta pair. Two sets of weights combine shared stage derivatives to estimate the endpoint.

$$
\mathbf y_{n+1}^{(p)}
=\mathbf y_n+h\sum_j b_j^{(p)}\mathbf k_j,\quad p\in\{4,5\},
\qquad
\mathbf e=\mathbf y_{n+1}^{(5)}-\mathbf y_{n+1}^{(4)} .
$$

The endpoint difference estimates local integration error. The solver uses absolute and relative tolerances to decide whether to accept the fifth-order state or repeat the trial with a smaller step magnitude. A rejected trial leaves $(t_n,\mathbf y_n)$ available as the starting point for the retry. This error estimate concerns numerical integration. A comparison with measured truth assesses the model separately. [MathWorks, ODE45](https://www.mathworks.com/help/matlab/ref/ode45.html) · [MathWorks, tolerance options](https://www.mathworks.com/help/matlab/ref/odeset.html)

**How the handwritten prediction fits.** A one-slope prediction gives $\mathbf R_{\rm pred}=\mathbf R_n+h\mathbf V_n$ and $\mathbf V_{\rm pred}=\mathbf V_n+h\mathbf a_{{\rm tot},n}$. A negative $h$ gives the subtraction appropriate to a backward step. The earlier predictor–corrector used an acceleration at the predicted endpoint to correct the step. ODE45 uses the paired estimates above and can interpolate its accepted solution to the requested output times. [MathWorks, integration interval](https://www.mathworks.com/help/matlab/ref/ode45.html)

## 3. Inside the drag subsystem

### Atmosphere and air data

```mermaid
flowchart LR
    R["ECI position R"] --> H["Altitude"]
    H -->|"height H"| A["Atmos"]
    A -->|"density and sound speed"| F["Mach, Reynolds number and dynamic pressure"]
    H -->|"height H"| F
    S["ECI position and velocity"] --> U["Velocity relative to co-rotating air"]
    U -->|"airspeed U"| F
    U -->|"air-relative ECI vector"| V["Direction for the final acceleration"]
```

`Altitude(R)` produces $H$. The drag function interprets the first two outputs of `Atmos(H)` as density $\rho$ and local sound speed $a_s$. Its airspeed comes from subtracting atmospheric co-rotation from object velocity. Both velocities use ECI components.

$$
\mathbf V_{\rm atm}=\boldsymbol\Omega_E\times\mathbf R,\qquad
\mathbf V_{\rm rel}=\mathbf V-\mathbf V_{\rm atm},\qquad
U=\|\mathbf V_{\rm rel}\|.
$$

For $U>0$, Mach is $U/a_s$, the Reynolds callback receives $(H,\rho,U)$, and dynamic pressure is $q=\tfrac12\rho U^2$. The direction $\mathbf V_{\rm rel}/U$ also goes directly to the final acceleration calculation. At $U=0$, the function returns a zero acceleration vector and empty `aero` before querying the atmosphere or coefficient tables.

### From flow quantities to acceleration

```mermaid
flowchart LR
    F["Mach and Reynolds number"] --> B["Body-axis coefficient tables"]
    A["Stage angle of attack"] --> B
    B -->|"axial, normal and side"| W["Body-to-wind coefficient projection"]
    A -->|"same angle"| W
    W -->|"drag coefficient"| D["Return ECI drag acceleration"]
    Q["Dynamic pressure, reference area per mass and ECI direction"] --> D
```

The attachment’s `reynoldsFromAtmos` raises `Drag:ReynoldsNotConfigured`. The diagram beyond that call describes the path when the working study supplies a Reynolds value. The source comments distinguish ordinary dimensionless Reynolds number from unit Reynolds number, which has inverse-length units. The callback and table need the same convention. *Source lines 37–42, 67–113 and 250–258.*

## 4. How the aerodynamic tables are stored and read

**One axial slice.** The input is a vector of structs with one element per Reynolds breakpoint. Its fields, in order, are a Reynolds scalar, a header, a vector of Mach breakpoints and a data matrix. The reader takes field positions 1, 3 and 4. Each matrix row belongs to an angle in degrees. Its first column contains that angle. The remaining columns hold coefficients at the Mach breakpoints for this slice.

| First column of `data` | Column 2 at $M_1$ | Column 3 at $M_2$ | … | Last column at $M_{n_M}$ |
| --- | --- | --- | --- | --- |
| $\alpha_1$ | $C_{11}^{(k)}$ | $C_{12}^{(k)}$ | … | $C_{1,n_M}^{(k)}$ |
| $\alpha_2$ | $C_{21}^{(k)}$ | $C_{22}^{(k)}$ | … | $C_{2,n_M}^{(k)}$ |
| $\alpha_i$ | $C_{i1}^{(k)}$ | $C_{i2}^{(k)}$ | … | $C_{i,n_M}^{(k)}$ |

The superscript $k$ identifies a Reynolds slice. Within that slice, $i$ selects an angle row and $j$ a Mach column. In the example layout with 39 angle rows and 19 Mach breakpoints, `data` is $39\times20$. The actual data arrays are external to the uploaded function.

```mermaid
flowchart LR
    Q["Query Mach and angle"] --> L["Evaluate the lower Reynolds slice"]
    Q --> U["Evaluate the upper Reynolds slice"]
    L --> B["Blend the slice values at the query Reynolds number"]
    U --> B
    B --> C["Interpolated body-axis coefficient"]
```

**Preparation.** `prepareDragSlices` sorts the angle rows and Mach columns within each slice, reorders the coefficient entries with them, then sorts the slices by Reynolds breakpoint. At fixed $\alpha$, it interpolates the angle rows once and caches a Mach curve per slice. A time-varying $\alpha$ retains both axes in a Mach-by-angle interpolant. The persistent model reuses this preparation on later calls.

**Evaluation.** `dragCoefficientAt` evaluates each required slice at the queried Mach and angle using linear interpolation. Each slice can have its own Mach breakpoints. For a query strictly between two Reynolds breakpoints, the interpolated slice values $C_k$ and $C_{k+1}$ are combined as

$$
w=\frac{\mathrm{Re}-\mathrm{Re}_k}{\mathrm{Re}_{k+1}-\mathrm{Re}_k},\qquad
C=(1-w)C_k+wC_{k+1}.
$$

An exact Reynolds breakpoint uses only its own slice. The reader rejects queries outside the required Mach, angle or Reynolds ranges.

| Coefficient | Dataset described in the study | Behavior in the attachment |
| --- | --- | --- |
| Axial $C_A$ | Reynolds number, Mach and angle | Uses the Reynolds slices illustrated above. |
| Normal $C_N$ | Mach and angle | Calls the same Reynolds-sliced reader as the axial table. With one stored slice, only that Reynolds value passes the range check. |
| Side $C_Y$ | Optional | The configured side table is disabled, yielding zero. |

The result at this stage is a **body-axis force coefficient**. The wind-axis drag coefficient is obtained on page 6. *Source lines 19–64, 126–234 and 236–248.*

## 5. Angle of attack on the flight clock

```mermaid
flowchart LR
    H["Representative angle history"] --> P["Evaluate the angle provider"]
    T["ODE45 stage time"] --> P
    P -->|"angle in degrees"| B["Select body-axis coefficients"]
    P -->|"same angle"| W["Project body coefficients onto wind axes"]
    B -->|"body coefficients"| W
```

In the described study, the reference flight supplies a prescribed angle history. If a run covers 100–120 s and ODE45 evaluates a stage at **112.3 s**, the matching point on the reference flight clock is **112.3 s**. The elapsed time since the interval began is 12.3 s. This distinction matters whenever the reference series uses the original flight clock.

For illustration, a linear time provider with saved samples at 112 s and 113 s would return

$$
\alpha(112.3)=0.7\,\alpha(112)+0.3\,\alpha(113).
$$

This is an example of querying an external history. The attachment calls whichever angle function was configured. The single angle value from that call feeds the table lookup and the body-to-wind projection.

| Angle source | What happens |
| --- | --- |
| Fixed value | The attachment sets `cfg.alphaDeg = 0` degrees. A scalar angle needs no time query. |
| Fourier function | The commented example prescribes a mean plus sine and cosine terms, with phase referenced to `tRef`. |
| Sampled history | The study describes an external function that evaluates the representative flight history at the stage time. The attachment supports a time function but contains no measured-history loader. |

Angle of attack describes the body’s orientation relative to the flow. Launch loft, used in the separate calibration study, labels a run. The quantity used here is angle of attack. *Source lines 22–35, 67–81, 163–177 and 236–247.*

## 6. From body coefficients to ECI drag acceleration

```mermaid
flowchart LR
    B["Body coefficients and angle"] --> W["Project onto wind axes"]
    W -->|"drag coefficient"| G["Compute drag magnitude"]
    W -->|"lift and side coefficients"| T["Aerodynamic diagnostics"]
    Q["Dynamic pressure and area per mass"] --> G
    G --> D["Return ECI drag acceleration"]
    V["Opposite air-relative unit vector in ECI"] --> D
```

**Body axes to wind axes.** In this source the positive body directions are axial aft, normal up and side right. At zero sideslip, `bodyToWindZeroSlip` resolves the coefficients onto the wind axes. The MATLAB trigonometric functions take the angle in degrees.

$$
C_D=C_A\cos\alpha+C_N\sin\alpha,\qquad
C_L=C_N\cos\alpha-C_A\sin\alpha,\qquad C_S=C_Y .
$$

At the active $0^\circ$ setting, $C_D=C_A$ and $C_L=C_N$. At nonzero $\alpha$, a normal coefficient can contribute to drag. The returned acceleration uses $C_D$. The lift and side coefficients are available as diagnostics.

**Magnitude and direction.** The file uses `K_norm` for reference area divided by mass, and `inverseBeta = K_norm * CD`. Dynamic pressure times `inverseBeta` gives a magnitude in m/s². The code applies that magnitude opposite the air-relative unit vector, whose components are already expressed in ECI.

$$
\mathbf a_{\rm drag}
=-q\,\frac{S_{\rm ref}}{m}\,C_D\frac{\mathbf V_{\rm rel}}{U},\qquad U>0 .
$$

The projection changes the axes used to interpret the **coefficients**. The final multiplication constructs an **ECI vector**. Since the output has the same frame as the gravity acceleration, the sum on page 1 needs no additional rotation.

**Returned quantities.** `a_drag` has the same vector shape as the input velocity. Optional `aero` reports Mach, Reynolds number, angle, body and wind coefficients, dynamic pressure and inverse beta. Optional `cdMap.evaluate` evaluates the coefficient surface over Mach and Reynolds number at the current angle. The separate fitted multiplier from the calibration study is outside this version of the function. *Source lines 37–42, 78–114 and 236–248.*
