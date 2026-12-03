# Aerodynamic drag in the trajectory propagator

Speaker script and technical reference

## Slide 1. Estimating drag from axial and normal force data

### What I would say

“My goal was to make the drag estimate in the trajectory propagator more representative of the available aerodynamic data. We already had an axial-force table and a normal-force table. My contribution was to read those tables at the current flow condition and resolve the part of their force that acts as drag. The existing gravity model supplies the other acceleration.”

### Assumptions to introduce here

The model follows the translation of a point mass in three spatial dimensions. Orientation is prescribed through one effective angle of attack for each run. The model assumes zero sideslip and applies drag as its only aerodynamic force. A three-component acceleration can point anywhere in ECI while still representing only one type of aerodynamic force.

There are two different tables in this story. The aerodynamic database describes how body-axis forces depend on flow conditions. The empirical loft table assigns a single effective angle to a run. The same angle goes into both the body-force lookup and the later projection onto the drag axis. Quantifying a change in trajectory accuracy requires a comparison with reference data.

### What comes from the attachment

The uploaded MATLAB file shows the table reader, the coefficient signs, the use of air-relative velocity and the drag vector calculation. It contains a fixed default of zero degrees and a commented time-function option. The loft-indexed angle choice follows the current study description. The numerical calibration entries and accuracy results were not supplied with this revision.

## Slide 2. The six states are position and velocity

### What I would say

“The top row reads left to right. I supply the initial position, initial velocity and the time span. At each trial state, the dynamics function has two jobs. It returns velocity as the derivative of position, and it adds gravity and drag to get the derivative of velocity. ODE45 integrates those six rates and returns the time history.”

### Read the state and its derivative separately

ECI means Earth-centered inertial. Each of the vectors R and V has three components in those axes. In SI units, the first three state entries are in metres and the last three are in metres per second.

$$
\mathbf{y}=(R_x,R_y,R_z,V_x,V_y,V_z)^\mathsf{T}
$$

$$
\dot{\mathbf{R}}=\mathbf{V},\qquad \dot{\mathbf{V}}=\mathbf{a}_{\rm grav}+\mathbf{a}_{\rm drag}
$$

The first three entries of the derivative are velocities. The last three are accelerations in m/s². A history row at time t therefore contains position and velocity. Acceleration can also be recorded as a diagnostic if the caller requests it.

### How much to say about the solver

ODE45 uses an explicit adaptive method. It evaluates the dynamics at trial states, estimates local integration error and adjusts the step. For a particular run, report the recorded relative tolerance (RelTol), absolute tolerance (AbsTol) and maximum step (MaxStep) if one was set. Label the spacing of requested output times separately. ODE45 can return a regularly spaced history while using variable internal steps. The solver settings and output interval for this study were not supplied.

Sources. [MathWorks, ode45](https://www.mathworks.com/help/matlab/ref/ode45.html) and [Summary of ODE Options](https://www.mathworks.com/help/matlab/math/summary-of-ode-options.html).

## Slide 3. Air data supply the lookup coordinates and force scale

### What I would say

“Position gives altitude. Our atmosphere interface returns density and local sound speed at that altitude. The velocity we need is motion relative to the surrounding air. Its magnitude gives airspeed. Mach and Reynolds number locate the flow condition in the aerodynamic data. Dynamic pressure comes back later to turn a coefficient into a force.”

### Altitude, atmosphere and relative velocity

$$
H=\mathrm{Altitude}(\mathbf{R}),\qquad (\rho,a_s)=\mathrm{Atmos}(H)
$$

The attachment models the air as co-rotating with Earth. The atmospheric velocity and the object velocity use ECI components, so their difference also uses ECI components. Writing U for the magnitude keeps airspeed distinct from any one velocity component.

$$
\mathbf{V}_{\rm air}=\boldsymbol{\Omega}_{E}\times\mathbf{R},\qquad
\mathbf{V}_{\rm rel}=\mathbf{V}-\mathbf{V}_{\rm air},\qquad U=\|\mathbf{V}_{\rm rel}\|
$$

$$
M=U/a_s,\qquad \mathrm{Re}=\rho U L_{\rm ref}/\mu,\qquad q=\frac{1}{2}\rho U^2
$$

Mach and ordinary Reynolds number are dimensionless. Dynamic pressure q has pressure units (Pa). The expression for Reynolds number uses the database’s reference length and dynamic viscosity. A unit-Reynolds convention uses ρU/μ, with inverse-length units. The old attachment delegates this calculation to a callback that still contains a placeholder.

### Where the sound speed comes from

The caller reads sound speed directly from Atmos. Under an ideal-gas model, the corresponding relation is shown below. It depends on temperature T, the specific gas constant and the ratio of specific heats. A density output alone does not determine it. The internal atmosphere implementation was not supplied.

$$
a_s=\sqrt{\gamma R_{\rm gas}T}
$$

Sources. [NASA Glenn, Reynolds Number](https://www.grc.nasa.gov/www/k-12/airplane/reynolds.html), [Speed of Sound](https://www.grc.nasa.gov/www/k-12/VirtualAero/BottleRocket/airplane/sound.html) and [Drag Equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/).

## Slide 4. Each run uses one effective angle of attack

### What I would say

“I assign one effective angle of attack to each run using its loft angle. The entries came from empirical agreement with reference runs. For a loft between stored entries, I interpolate the effective angle once. I hold that value throughout the run, even as the airspeed and atmosphere change.”

### Three angles with different meanings

The loft angle labels the run. Angle of attack describes the direction of the air-relative velocity in the body’s longitudinal plane. Sideslip describes its lateral component. The reduced model represents the longitudinal airflow angle by an effective value. It has no attitude history from which to infer instantaneous pitch, yaw or angle of attack.

The input column of the empirical table contains loft breakpoints in degrees. Its output column contains the effective angle of attack in degrees. In the deck, λ denotes loft, and α with a star denotes the selected angle. The notation below describes the table’s role.

$$
\alpha^* = A(\lambda_{\rm run}),\qquad \alpha(t)=\alpha^*\quad\mathrm{throughout\ the\ run}
$$

Changing the run label can select another angle. Within any one run, both the coefficient lookup and the projection use the same selected angle. An effective value can absorb several sources of model discrepancy. Agreement with reference positions or speeds alone does not identify the actual attitude of the body.

### How to read the example table

The neighboring entries on the slide are symbolic. The numerical angles, entry count, actual spacing, and any rule for extrapolation are unverified. The study specifies interpolation between lofts. The specific interpolation rule for this empirical table was not supplied. The five degrees on the next slide is an illustrative angle of attack at which to read an aerodynamic table. It is distinct from any spacing between loft breakpoints.

## Slide 5. A fixed angle selects one Mach curve per Reynolds slice

### What I would say

“Imagine the run uses five degrees. Pick one Reynolds subtable and look down its first column for that angle. Reading across gives the axial coefficient at the Mach breakpoints for this Reynolds value. Do the same at the other Reynolds slices. We now have a Mach curve per slice. The lookup can move across the Mach–Reynolds plane as the state changes.”

### Read the storage layout

One axial subtable corresponds to one Reynolds breakpoint. Its struct contains a Reynolds scalar, a header, a Mach vector and a coefficient matrix. Each matrix row carries an angle in its first column. Each remaining column corresponds to a Mach breakpoint from the separate vector. For example, 39 angle rows and 19 Mach values would give a 39-by-20 matrix. The dimensions illustrate the storage layout.

If the selected angle is stored exactly, use that row. Otherwise, interpolate between the neighboring angle rows at each Mach breakpoint. This yields a curve of coefficient against Mach for this Reynolds slice. The fixed-angle path in the attachment prepares such curves once for the configured angle. Each slice may have a different Mach grid. If the selected angle lies between rows i and i+1, the angle weight s gives the coefficient at Mach column j in Reynolds slice k. The C entries in the expression below are the stored axial coefficients.

$$
s=\frac{\alpha^*-\alpha_i}{\alpha_{i+1}-\alpha_i},\qquad
c_k(M_j)=(1-s)C_{ij}^{(k)}+s C_{i+1,j}^{(k)}
$$

### Read the figure

The right-hand plot has Mach on its horizontal axis and Reynolds number on its vertical axis. The points Q1, Q2 and Q3 illustrate successive queries on one fixed-angle plane. Their locations and connecting lines are schematic. A point identifies a lookup condition. A coefficient would be the value read at that point. No measured path or coefficient magnitudes were available for the sample deck.

## Slide 6. How two Reynolds slices give one axial coefficient

### What I would say

“I first evaluate the lower and upper Reynolds slices at the same Mach and the same angle. Each gives an axial coefficient. I then weight the two values by how far the query lies between their Reynolds breakpoints. The fraction is measured along the Reynolds axis.”

### Inside each slice

Suppose the query Mach falls between two breakpoints on slice k. After the fixed-angle row has been selected or interpolated, compute the within-slice Mach weight and read the curve linearly. Here the two c values on the right are coefficients at the neighboring Mach breakpoints.

$$
u=\frac{M-M_j}{M_{j+1}-M_j},\qquad
C_k=(1-u)c_k(M_j)+u\,c_k(M_{j+1})
$$

Use the upper slice’s own Mach breakpoints to evaluate the same query Mach there. This gives the second coefficient. The two intermediate coefficients are now comparable because they refer to the same Mach and effective angle.

### Between slices

$$
w=\frac{\mathrm{Re}-\mathrm{Re}_k}{\mathrm{Re}_{k+1}-\mathrm{Re}_k},\qquad
C_A=(1-w)C_k+wC_{k+1}
$$

At the lower breakpoint the lower value gets all the weight. One quarter of the way to the upper breakpoint, the shares are three quarters and one quarter. An exact breakpoint calls for a single slice. The attachment rejects queries outside a required table range.

### Which table needs this final blend?

The study describes axial force as a function of Reynolds number, Mach and angle. Its normal-force data are described as a function of Mach and angle. A genuinely two-dimensional normal table needs only the within-table interpolation. The uploaded reader uses a Reynolds index for every configured table. Its range check accepts a single stored slice only at that slice’s Reynolds value. The final presentation should identify the normal-table axes used in the current build.

## Slide 7. Body-axis force data give the wind-axis drag coefficient

### What I would say

“The axial and normal coefficients are body-axis quantities. At the selected angle, each has a component along the drag direction. Using our signs, I add the axial coefficient times cosine and the normal coefficient times sine. That gives one scalar drag coefficient. Dynamic pressure and area per mass set its acceleration magnitude. The direction comes from the air-relative velocity already expressed in ECI.”

### Projection and magnitude

The attached function defines positive axial force aft and positive normal force up. Its trigonometric functions take degrees. With these signs and zero sideslip, the drag projection is

$$
C_D=C_A\cos\alpha^*+C_N\sin\alpha^*.
$$

At zero angle this reduces to the axial coefficient. At a nonzero angle a normal force can project onto the drag direction. Including this contribution does not apply a separate lift acceleration. The model retains only the wind-axis drag component.

$$
D=q S_{\rm ref}C_D,\qquad K_{\rm norm}=S_{\rm ref}/m,\qquad |\mathbf{a}_{\rm drag}|=qK_{\rm norm}C_D
$$

### Direction and units

For positive airspeed, the direction opposing motion through the air is the negative air-relative unit vector. Its components are already in ECI, so the drag acceleration can enter the same sum as gravity. The body-to-wind operation acts on force coefficients. This source forms the acceleration directly in ECI.

$$
\mathbf{a}_{\rm drag}=-q\,\frac{S_{\rm ref}}{m}\,C_D\frac{\mathbf{V}_{\rm rel}}{U},\qquad U>0
$$

Pressure times area gives newtons. Dividing by mass gives m/s². At zero airspeed the attachment returns a zero drag acceleration before forming a unit vector. An opposite sign convention for either body-axis coefficient would require revisiting the projection signs.

Source. [NASA Glenn, Drag Equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/). Projection signs follow the supplied MATLAB function.

## Slide 8. What changes when the angle of attack changes?

### What I would say

“Changing angle of attack can change the frontal silhouette and the aerodynamic loading. The coefficient tables capture loading as a function of angle, and the projection resolves it along the drag direction. If the database uses a fixed reference area, I use that same area throughout. The second question is sideslip. A flow vector can tilt inside the longitudinal plane while its lateral component stays zero.”

### Does a nonzero angle of attack create sideslip?

For the usual body-axis velocity components u, v and w (forward, right and down), sideslip measures the lateral component of motion through the air. With airspeed U greater than zero, the conventional definitions can be written

$$
\alpha=\mathrm{atan2}(w,u),\qquad \beta=\arcsin(v/U).
$$

For forward flow with positive u, take v equal to zero and w different from zero. The result has zero sideslip and nonzero angle of attack. Pitch and yaw describe body orientation relative to a reference frame. The flow angles depend on the direction of the air as seen by the body. Zero sideslip also leaves room for a normal force or lift. Omitting an independent lift or side force is a choice about which forces this model carries.

### Do I change the reference area when the silhouette changes?

A projected frontal area is geometric. A coefficient reference area is the denominator the database producer used to normalize force. If the axial and normal tables share a fixed reference area, the product below reconstructs the drag force at each angle. Applying a second projected-area factor would generally count the same geometric effect twice.

$$
C_D(\alpha)=\frac{D(\alpha)}{q S_{\rm ref}},\qquad D(\alpha)=qS_{\rm ref}C_D(\alpha)
$$

If the data use an angle-dependent projected area, the calculation must use that same convention, or the coefficients must first be expressed on a common fixed area. The cosine and sine project directions. The angle dependence of the tabulated axial and normal coefficients carries the underlying change in loading. The file shows a fixed area-to-mass factor. The database’s normalization needs its source documentation.

Sources. [MathWorks, Incidence, Sideslip, & Airspeed](https://www.mathworks.com/help/aeroblks/incidencesideslipairspeed.html) and [NASA Glenn, Drag Equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/).

## Suggestions for the final presentation

### Give the interpolation one uninterrupted explanation

On slide 5, highlight one angle row. On slide 6, use the same color for that query in both Reynolds slices. Walk the audience through the quarter-weight example before showing another figure. If you have a real lookup trace for the talk, label its axes, angle, run and direction of time. Reserve the existing schematic for explaining the method.

### Use one measured comparison for the accuracy claim

After the method, show the same reference case and interval for the baseline and revised results. State the metric, units, study interval and whether the case contributed to the empirical angle assignment. A result from a calibration case establishes agreement on that case. Label an independent comparison separately if one is available. Until values are available, describe improved accuracy as the goal.

### Put the implementation facts beside the right slide

Attach the actual RelTol, AbsTol, any explicit MaxStep, and output sampling interval to slide 2. Take the values from the run configuration. For slide 4, show the recorded loft table only after checking the breakpoint count, units and spacing. For slides 6–8, quote the normal-table axes, coefficient signs, Reynolds convention and coefficient reference area from the current database documentation. These facts answer distinct questions and each belongs beside the equation it qualifies.
