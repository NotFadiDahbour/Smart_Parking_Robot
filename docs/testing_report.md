# M3 simulation test report

**Independent rigid-body result:** 11/11 feasible parking trials passed with the final contact model, plus 1/1 blocked-destination safety test. **Native result:** 12 M3 launches attempted, zero completed simulations. **Physical robot:** no measurements. Treat these as three different evidence categories.

## Baseline audit and native launch evidence

The M2 source, controller, PROTOs, scene, textures, layout, README and test runner were inspected. The installed release marker was R2027a. The original route used GPS and compass for steering and encoders to confirm rest. Its 360-sample LiDAR was available but disabled. Its drives were 0.095 m radius, 0.42 m apart, 8 rad/s maximum, 6 rad/s² acceleration and 1.2 N·m torque. The rear caster and chassis mass were carried over. The M2 desktop runner was launched once and used its temporary copy.

Webots returned 134 at Qt display startup for the M2 baseline and every scheduled M3 native case. The command-line options included batch, fast/realtime and no-rendering. An additional no-rendering launch still needed the Qt platform connection. A direct Wayland test reported “Operation not permitted”. Xvfb was unavailable. No native parsing, rendering, movement, sensor startup, parking, reset or video result follows from these attempts.

The launcher generated all five world variants. A separate reader expanded their local PROTOs against the installed node-field definitions, found both controllers and devices, and resolved the assets. Native Python bindings and adapter method names were checked on Python 3.14.4. These were static/interface checks. The historical M2 independent 42.5 s result used a different course and estimator. It was excluded from the M3 comparison.

Reproduce the scene check with `python3 -B tests/check_worlds.py`. [Static scene-check output](../results/summaries/scene-schema-check.txt).

Raw native launch outcomes are in [the native attempt ledger](../results/summaries/20261211-030236-2493f-attempts.csv) and [the console transcript](../results/summaries/native-launch-console.txt).

## Independent experiment

The Linux harness uses the installed Webots ODE library as a separate physics engine. The simulation includes a weighted chassis, two hinge-motor wheels, a ball-joint caster, friction, per-step motor acceleration and mapped collision shapes. Hinge rates sampled every 16 ms accumulate encoder angle. The scanner raycasts axis-aligned obstacle boxes at the sensor height and returns sensor-local points every 128 ms. It does not render Webots' optical LiDAR pipeline. Dynamics use projected boxes for bollards and an explicit reserve for planters. The entire run executes in a fresh process. A separate recorder sees simulated body truth, contacts and encoder estimates. No reference pose or fixture location goes into the navigation decision.

Acceptance bounds, case count and scoring are specified in [the evaluation protocol](evaluation_protocol.md). All feasible trials enter the denominator even when the onboard controller incorrectly declares success. The D test is judged separately. No random noise is sampled. Fixed trial indices set deterministic spawn offsets, encoder biases or deployment times. Repeated cases are reproducible perturbations, not independent statistical samples of arbitrary car parks.

## What improved

The early standard-tire trial steered with encoders and reached its estimated target, but measured body position missed P03 by about 29 cm. Validated line-of-sight shortcuts reduced the number of turns and travel time, yet a standard-tire P03 pilot still missed the true target by about 24 cm. The discrepancy grew during turns. To test whether tread contact geometry contributed, the final comparison varied only the central **collision contact width**, from the original 43 mm to 10 mm. The outer visual tire stays 43 mm wide. Both native profiles specify the same full-width wheel inertia, matching the independent rig. The measured results support this change in the independent rig. The experiment does not establish the exact mechanism of physical tire slip or a hardware modification recommendation.

| Feasible trials only | Original 43 mm | Final 10 mm |
| --- | ---: | ---: |
| Verified parks / 11 | 2 / 11 | **11 / 11** |
| Mean true parking position error | 25.60 cm | **6.84 cm** |
| Mean absolute final heading error | 7.80° | **1.47°** |
| Mean per-run localization error | 8.57 cm | 2.39 cm |
| Mean per-run localization RMSE | 11.52 cm | 3.10 cm |
| Maximum sampled localization error | 37.60 cm | 16.82 cm |
| Mean simulation time to first sampled terminal state | 36.12 s | 35.64 s |
| Mean traveled distance | 7.02 m | 7.00 m |
| Minimum sampled conservative clearance | 0.333 m | 0.305 m |
| Obstacle-contact episodes | 0 | 0 |
| Separate D safety pass | 1 / 1 | 1 / 1 |

The mean parking position error fell by **73.3%**. Smaller clearance on the revised routes is reported as measured. In E, the injected left and right scale errors partly offset the baseline model’s turning drift. Those two baseline trials passed. The final E trials passed with only about 0.8 cm margin to the 15 cm threshold. More uncertainty testing is warranted before making a stronger robustness claim.

![Measured before/after comparison of mean true parking error](../results/charts/ode/20261211-030357-a5f30/07_improvement.png)

## Every final-pair trial

In the table, each time is simulated seconds and each error is measured at the end of the hold. D stopped away from its blocked goal, so no parking-error pass is assigned. The machine-readable summary retains its actual distance to the blocked goal.

| Case | Bay | 43 mm result | 43 mm error | 10 mm result | 10 mm error | 10 mm yaw error | 10 mm time | 10 mm replans |
| --- | --- | --- | ---: | --- | ---: | ---: | ---: | ---: |
| A0 | P03 | Failed tolerance | 23.99 cm | Parked | 4.89 cm | 1.62° | 35.33 | 0 |
| A1 | P03 | Failed tolerance | 23.82 cm | Parked | 4.88 cm | 1.61° | 35.33 | 0 |
| A2 | P03 | Failed tolerance | 24.16 cm | Parked | 4.91 cm | 1.64° | 35.33 | 0 |
| A3 | P03 | Failed tolerance | 23.72 cm | Parked | 4.88 cm | 1.59° | 35.33 | 0 |
| B0 | P03 | Failed tolerance | 36.08 cm | Parked | 5.71 cm | 0.75° | 41.22 | 2 |
| B1 | P03 | Failed tolerance | 38.31 cm | Parked | 6.44 cm | 0.85° | 41.86 | 1 |
| B2 | P03 | Failed tolerance | 37.72 cm | Parked | 5.68 cm | 1.03° | 41.60 | 1 |
| C0 | P07 | Failed tolerance | 23.99 cm | Parked | 4.89 cm | 1.62° | 35.33 | 0 |
| C1 | P05 | Failed tolerance | 26.78 cm | Parked | 4.47 cm | 0.72° | 20.35 | 0 |
| D0 | P03 | Safe hold | — | Safe hold | — | — | 18.82 | 5 |
| E0 | P03 | Parked | 11.46 cm | Parked | 14.24 cm | 2.39° | 35.20 | 0 |
| E1 | P03 | Parked | 11.60 cm | Parked | 14.20 cm | 2.40° | 35.20 | 0 |

## One obstacle encounter

In independent B0 the works barrier appeared at 6.400 s after the initial plan. At the 6.528 s log sample the state was OBSTACLE_DETECTED and both commanded wheel rates were zero. At 7.040 s the robot was following an updated route. As more of the obstruction was observed, it stopped again at 13.312 s and followed a second replan by 13.824 s. At 41.216 s it had parked. Measured final position error was 5.71 cm, heading error 0.75° and obstacle contacts zero. The two independent-rig planning requests after the initial plan consumed approximately 1.29 ms total of host computation in this run. B1 and B2 each required one replan. D0 exhausted its bounded retries at about 18.82 s. Raw samples, plan history and the separate hold measurements are retained. [B0 trace](../results/logs/20261211-030357-a5f30-ode-center_tread-B0.csv) · [B0 plan history](../results/logs/20261211-030357-a5f30-ode-center_tread-B0.plans.json).

## How to read the files

- `results/logs/*.csv` has one series per completed final-cohort run. The nominal rate is 7.8125 Hz. Native status transitions also generate packets. Columns include identifiers, time, state, estimates and truth, wheel angles, commands, localization error, front scan clearance, current waypoint, active path length, distance, replans, time spent planning, contacts and any terminal reason.
- `*.plans.json` gives simulation time and world waypoints for each successful plan. `*.summary.json` contains the observed terminal state and independent verdict for one run. The combined [run-summary CSV](../results/summaries/run_summary.csv) has one row per completed run in the active logs directory. The [comparison CSV](../results/summaries/20261211-030357-a5f30-comparison.csv) describes this specific paired session.
- Coordinates and distances use metres, time uses simulated seconds, raw yaw uses radians and error angles use degrees. Encoders are raw radians; motor commands are rad/s. E applies scale factors only to the localization inputs. Estimated speed commands and wheel speeds are commands rather than measured translation.
- Localization error compares estimated position to body truth at each sample. RMSE is per trace. Aggregate RMSE in the table is the average of per-run RMSE values. Travel distance is sampled true body displacement. `odom_m` is the distance estimated from wheel motion.
- Times use the first logged terminal state. The independent observer continues for 1.1 s; `observed_through_s` records the last sample. Host planner computation uses perf_counter in milliseconds, including candidate search, waypoint processing and validation. It measures a different quantity from travel time.
- Collisions count transitions into non-pavement contact, rather than repeated contact points. ODE minimum clearance is sampled distance from the true body centre to the nearest modeled rectangle minus the 0.38 m enclosing radius. Native clearance is left blank because this geometry measurement is not implemented for the native observer. `scan_gap` is the front-sector sensor estimate and is blank if that corridor has no return.
- `results/pilots/` retains all 13 early runs, including misses. Their early `time_s` included the post-terminal hold. `results/development/initial_comparison/` retains the preceding 24-run comparison and its failures. The dynamic-map filter was subsequently refined to accept protruding obstacles near static safety halos. The 24 final measurements above were rerun with that refinement. The cohorts are not pooled.
- `results/charts/ode/20261211-030357-a5f30/` contains eight labeled PNG figures. Native charts require completed native logs. No native position, collision or timing measurements have been filled in for failed launches.

## Acceptance checklist

| Item | Disposition | Evidence or remaining work |
| --- | --- | --- |
| M2 preservation and self-contained M3 copy | Verified at packaging | Content hashes of original files checked, M2 ZIP retained, new archive compared byte-for-byte with the M3 sources. Requested sibling location requires desktop extraction. |
| Geometry and all five world variants | Static check passed | 67 top-level nodes per variant, PROTO fields, local assets, controller arguments and Display resolved using installed schemas. |
| A*, map/coordinates, inflation, corner cutting, selection, odometry, transformations, safety and wheel conversion | Passed independent tests | 25 standard-library unit tests, including analytical wheel cases and a normal closed-loop rolling-model run. |
| Physical-wheel simulation, stability, reachable targets, final pose and rest | Passed in independent ODE rig | Final feasible 11/11. Three free destinations exercised, no obstacle contacts. |
| LiDAR-driven blocking, braking, updated map, detour and safe no-path handling | Passed in independent rig | B0–B2 detours and D0 safe stop. The independent scanner uses geometric rays. Native point-cloud behavior awaits a desktop run. |
| Unmodified 43 mm baseline reached aggregate parking target | Failed | Nine of eleven feasible trials exceeded the independently checked tolerances. Failed runs remain in the CSV. |
| Native world opening, devices, wheel behavior, collisions, final pose, reset | Unverified | All 12 scheduled launches stopped before world loading. Native parking success rate is unavailable. |
| Live dashboard, target marker, visuals, screenshots and native movie | Implemented, desktop verification pending | Capture instructions provided. No native screenshots or video claimed. |
| Structured logs, comparison and plots | Passed for independent evaluation | Recorded traces plus paired before/after and eight generated PNGs. |
| Windows, physical robot results and official M1 criteria | Unverified / external work | Test Windows separately, run team hardware trials and confirm course-specific thresholds. |
