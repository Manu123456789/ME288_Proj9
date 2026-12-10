# Trajectory propagator structure

The baseline propagates one object's position and velocity in Earth-centered inertial (ECI) coordinates. **The force models supply acceleration, the dynamics function assembles the six state derivatives, and the numerical integrator advances the state through time.**

## One propagation window

```matlab
[R,V,time,acc_grav,acc_drag] = propagate_traj(R0,V0,tStart,tStop,dt);
```

`R0` and `V0` are the ECI position in meters and velocity in m/s at `tStart`. The caller supplies the interval and time spacing. Each output row pairs a reported time with position and velocity. The two acceleration histories expose the gravity and drag contributions in m/s².

```mermaid
flowchart TD
    A["Window and initial state"] --> B["Numerical integrator"]
    B -->|"Time and state for this evaluation"| C["Dynamics function"]
    C --> D["Read velocity V from state"]
    C --> E["Gravity model using R"]
    C --> F["Drag model using R and V"]
    E --> G["Add ECI acceleration vectors"]
    F --> G
    D --> H["Stack velocity above acceleration"]
    G --> H
    H -->|"Six state derivatives"| B
    B --> I["Time, position and velocity histories"]
```

## What happens at one dynamics evaluation

| Part | What it does |
| --- | --- |
| State | Holds six numbers in order: three position components, then three velocity components. |
| Select V | Reads entries 4–6 of the state. Those velocities are already the three position rates. |
| Gravity model | Uses the current ECI position to return gravitational acceleration in ECI. |
| Drag model | Uses position to get altitude and atmospheric properties. Air-relative velocity and the aerodynamic tables determine drag at the run's fixed effective angle of attack. The result is an ECI acceleration vector opposing air-relative motion. |
| Dynamics function | Adds gravity and drag component by component, then returns the column vector below. |
| Integrator | Evaluates the dynamics at intermediate states and combines the rates to advance position and velocity. |

$$
\mathbf y=\begin{bmatrix}\mathbf R\\\mathbf V\end{bmatrix},
\qquad
\dot{\mathbf y}=\begin{bmatrix}\mathbf V\\
\mathbf a_{\rm grav}(\mathbf R)+\mathbf a_{\rm drag}(\mathbf R,\mathbf V)
\end{bmatrix}.
$$

Position and velocity carry forward. The effective angle of attack stays fixed for the run. Mach, Reynolds number, drag coefficient, and acceleration are calculated from the state at each evaluation.

## Which integrator?

The technical-basis presentation uses **MATLAB `ode45`**. It can evaluate the derivative several times before accepting a step. A requested output spacing of `dt` can therefore differ from the solver's internal step size. The earlier **Heun predictor–corrector** version evaluates rates at the start and at a predicted state, then averages them for its correction. Both versions use the same six-state model and force inputs.

## Where reseeding and plotting fit

For a window such as `[30 55]` seconds, the comparison script interpolates truth position and velocity at **30 s**, uses those as the seed, and calls the propagator through **55 s**. Each requested window gets its own truth seed. For error plots, the script interpolates truth to the reported propagation times so each subtraction compares positions at the same instant.

For an ECI plot, the script uses the positions directly. For an altitude/crossrange/downrange (ACD) plot, it supplies both histories to the frame converter at matching absolute times, using `tPOSIX = epoch0POSIX + tElapsed`. Frame conversion belongs to the comparison script. The dynamics above operate in ECI.

*Reference: Trajectory Propagator Technical Basis, especially pages 1–2 (state and solver) and 4–5 (drag model), together with the segmented trajectory comparison script.*
