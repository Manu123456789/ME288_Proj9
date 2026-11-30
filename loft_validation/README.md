# Loft and altitude validation in MATLAB

Extract the ZIP, open the extracted folder in MATLAB, and run `demo_loft_validation` for an example. The demo makes two figures, prints the tables, and checks known component offsets at the default horizon. Its coordinates, errors, and angle labels are manufactured to check the plots. They provide no measured performance evidence.

## Use your saved runs

1. Run the included copy of your existing `plot_segmented_trajectory.m` with the truth trajectory for one loft angle. Your original propagator is required for this step. For the early/late comparison, set `windows = [30 50; 50 70]` in that script. The raw ECI outputs work with either of its display settings.
2. Capture the variables from that run before processing the next case. Pick a new index for each distinct truth trajectory. Reusing an index replaces its case.

   ```matlab
   % Once at the start of a new study:
   % clear cases

   i = 1;                           % Change for each truth trajectory
   cases(i).label = 'Measured A';   % Label generated references separately
   cases(i).loftDeg = 15;           % Actual loft angle for THIS run
   cases(i).time = t;
   cases(i).R = r;
   cases(i).windows = windows;      % Start/stop pairs used to seed this run
   cases(i).segments = segments;
   ```

3. In `plot_loft_validation.m`, set `defaultACD` to your existing converter, and run the script with the collected `cases` in your workspace. It analyzes saved positions. You can change horizons and redraw without rerunning propagation. Set `horizonSec` (default 20), `showStarts` (all, or e.g. [30 50]), and optionally `toleranceM`. If the ACD origin or range direction differs by case, set `cases(i).toACD` to that case's converter. Each converter must use the same origin, axes and epoch for both histories in its case and across all of its windows. Its output is N-by-3 in meters, ordered altitude, crossrange, downrange.

Already have segment files? Fill the same fields directly. Truth needs at least two ordered timestamps, N-by-3 ECI positions in meters and one common clock in seconds. Segment k needs an increasing time vector and an N-by-3 ECI position array. The matching row of windows is the actual requested absolute [seed,stop]. Split known acquisition gaps before analysis. Interpolation treats adjacent finite samples as continuous.

## Read the results

- Figure 1 overlays the three signed errors (propagated minus truth) and the RSS of those errors against elapsed time since each requested seed. The component panels share a symmetric vertical scale. Dots mark the final available samples. Line color identifies angle, and style distinguishes seed times. The legend lists case, angle, and absolute seed. Colors and styles repeat in large sets.
- Figure 2 plots the same eligible endpoint errors against loft angle and against truth altitude at the selected horizon. The table also provides truth altitude at the seed. Each symbol is a window, including repeated windows from one case. Coincident points may overlap.
- In `results`, columns ending in H refer to the selected elapsed horizon. SeedRSS_m is the initial discrepancy. PeakThroughH_m is the largest sampled RSS from the seed through the horizon, including the interpolated horizon sample. FirstAboveTol_s is the first observed exceedance anywhere in the available record. A missing exceedance is not evidence beyond LastObserved_s. NaN also covers disabled tolerance or missing observations.
- In `byLoft`, AtHorizon counts windows with a valid endpoint. FullWindow counts windows with valid samples from seed through the horizon. PercentWithin uses FullWindow as its denominator. Case counts distinguish trajectories from windows. No endpoint is extrapolated, and windows that end early remain visible up to their last observation.

## Compare the two 20-second windows

Within one case, compare the rows with Seed_s of 30 and 50. SeedRSS_m should be near zero for a truth position reset. Read the signed component columns to see where the two end errors differ. Compare RSS_H_m with PeakThroughH_m to see if a small endpoint error hides an earlier excursion. Compare the truth altitudes in the same rows. These comparisons describe the observed windows; the seed state, altitude, speed, and phase can change together.

The ZIP includes a reference copy of the segmented comparison script. The independent validation script marks the reused ECI alignment, ACD conversion, signed differences, RSS and figure styling with REUSED comments.
