# DA480 · Smart Parking Robot M3

An encoder-localized differential-drive robot parks on a known miniature lot. It calculates a route with A*, measures unexpected obstacles with a roof LiDAR, brakes, updates its map and can drive a detour. The default demonstration requests P03 and introduces an orange roadworks barrier after the robot starts.

**Validation status.** The final independent rigid-body evaluation passed 11 of 11 feasible parking cases and the blocked-destination safety case. The 12 native Webots suite attempts stopped during Qt startup because the development sandbox could not connect to the display. Live Webots operation, reset, screenshots, video and Windows execution need a desktop check. No physical robot trials were performed. [Full results and acceptance checklist](docs/testing_report.md).

The [illustrated student workbook](docs/M3_study_guide.pdf) walks through the map, wheel equations, an actual independent obstacle encounter and the desktop steps.

## Start the demonstration

Use Webots **R2027a**, Python 3 and the complete extracted project. Python 3.14.4 imported the installed Webots bindings during development. The controller needs no pip packages. Run the commands below from the folder containing this README.

```bash
webots --mode=realtime worlds/smart_parking.wbt
```

Alternatively choose **File → Open World** in Webots. Open `worlds/smart_parking.wbt`, run in real time and look for the navigation map overlay and console state changes. For a recording start use `webots --mode=pause worlds/smart_parking.wbt`.

| Scenario | Ubuntu command | What to observe |
| --- | --- | --- |
| A · Clear aisle | `python3 -B scenarios/launch.py A` | Initial plan, encoder tracking, north-facing dock in P03. |
| B · Aisle works | `python3 -B scenarios/launch.py B` | Barrier appears, robot halts, orange cells appear, path changes and parking resumes. |
| C · Alternative bay | `python3 -B scenarios/launch.py C` | Same algorithm reaches P07, facing south. Add `--trial 1` for P05. |
| D · Closed destination | `python3 -B scenarios/launch.py D` | Physical closure covers P03. The robot waits, retries while stationary and reports NO_PATH. |
| E · Encoder sensitivity | `python3 -B scenarios/launch.py E` | Offset and rotated known start, small opposing encoder scale errors. Compare the blue estimated trail with purple reference. |

The launcher configures a temporary world and opens Webots. Closing the window returns to the terminal. Each run has a unique log ID. Use `--target P05` to choose a bay, `--target P01 --auto` to request automatic fallback, or `--webots "full path to executable"`. P01, P02, P04, P06 and P08 are initially occupied. Automatic fallback prefers the requested bay if reachable, otherwise the reachable free bay with shortest calculated path length. Static bay occupancy comes from the layout. Newly observed blockage of the selected destination triggers waiting and bounded retries.

## Changes from M2

| M2 | M3 |
| --- | --- |
| Prewritten straight–arc–straight route | A* searches the inflated parking grid from the current estimated pose. Each bay defines only its entry point and desired docking pose. |
| Simulated GPS and compass steer the motors | Wheel encoders integrate position and heading. GPS draws a reference on the dashboard. The Supervisor evaluates true motion separately. |
| LiDAR installed with scans disabled | 360-point LiDAR updates every 128 ms. Confirmed returns add temporary obstacles. A separate scan safety check can veto motor commands. |
| Fixed P03 paint | A movable green floor outline identifies the selected bay. Original cars, site furniture, chassis and camera are reused. |
| Fixed-course stop | Position, heading and encoder rest checks, independent body-motion evaluation, structured logs and charts. |

## Test and analyze

```bash
python3 -B -m unittest discover -s tests -v
python3 -B tests/check_worlds.py
python3 -B tests/run_suite.py webots
python3 -B tests/run_suite.py webots --paired
python3 -B analysis/charts.py --backend webots
```

The first native suite runs 12 cases with the final tread. The paired suite runs 24 matched cases including the baseline. The runner returns a nonzero exit status if any case fails its acceptance checks or the simulator cannot start. Every attempted launch remains in the attempts CSV. To capture genuine desktop views use `python3 -B scenarios/launch.py B --capture captures/B`, wait for the terminal state and one further second, then close Webots.

To reproduce the independent evaluation on Linux with the existing Webots ODE development headers, compiler and library, use the following commands. The build goes into a temporary directory. Use `--webots-home /path/to/webots` if needed.

```bash
python3 -B tests/run_suite.py ode --paired
python3 -B analysis/charts.py --backend ode
```

Charting requires Pillow. The development machine already had it. On a machine that needs it, create a separate analysis environment and use its Python. For example on Ubuntu:

```bash
python3 -m venv .venv-analysis
.venv-analysis/bin/python -m pip install -r analysis/requirements.txt
.venv-analysis/bin/python analysis/charts.py --backend ode
```

Generate the contact-width improvement figure from a paired session. Both profiles must have matching completed feasible cases. The analysis script rebuilds `results/summaries/run_summary.csv` and writes figures for one backend and experimental session at a time. Use `--session SESSION_PREFIX` to select a prior suite from its attempts CSV. The shipped figures use the independent ODE backend. [Measured before-and-after comparison](results/charts/ode/20261211-030357-a5f30/07_improvement.png).

## How the files fit together

| Location | Purpose |
| --- | --- |
| `worlds/`, `assets/`, `protos/` | Parking scene, baked textures, seven reusable models including the roadworks obstruction. |
| `maps/parking.json` | Grid geometry, physical obstacle projections, eight bays, starting pose and entrance. |
| `controllers/parking_controller/` | Webots devices, navigation state machine, occupancy grid, A*, encoder odometry, scan mapping, safety, motor control, dashboard and telemetry. |
| `controllers/scenario_monitor/` | Deploys test obstruction, updates visual target marker, observes contacts, pose and velocity, saves native results and screenshots. |
| `scenarios/` | Case definitions, trial variations and portable world launcher. |
| `tests/` | Unit tests, batch runner and optional independent ODE evaluation rig. |
| `analysis/` | PNG chart generator and its optional dependency. |
| `results/` | Raw traces, plans, summaries, all native attempt statuses, plots and earlier development measurements. |
| `docs/` | Architecture, algorithms, layout, evaluation protocol, test report, video and presentation guides. |

Read [the algorithms guide](docs/algorithms.md) beside the source, then [the presentation guide](docs/presentation_guide.md). The [recording guide](docs/M3_demo_guide.md) provides a timed 1–2 minute sequence.

## Windows and sharing

Extract the complete ZIP into a writable folder. Open the world in Webots R2027a. In Webots Preferences select a compatible local Python command if necessary. From PowerShell in the extracted project, use `python -B scenarios/launch.py B` and `python -B tests/run_suite.py webots`. If the launcher cannot find Webots on PATH, pass `--webots` with the full executable path. Windows charting can use `.venv-analysis\Scripts\python.exe`. The controller, native scenario runner and analysis use portable paths. The optional independent C rig build targets Linux. Windows has not been tested.

## Limitations, sources and disclosure

A known starting pose and fixed map are required. Odometry drifts with slip or wheel calibration error. A single horizontal LiDAR plane can miss low objects and overhangs. Known low curbs are pre-mapped. A confirmed obstacle can remain in the dynamic layer for 16 s after its last observation. The robot retries a blocked approach for a limited time and holds still on failure. This design targets this miniature parking court.

The lot, parked vehicles, robot, furniture and lettering textures derive from the original DA480 M2 project. The M3 barrier, target marker, algorithms and graphics were developed for this simulation. No separate distribution license was assigned to the project artwork. The baked Lato lettering uses Łukasz Dziedzic’s font under SIL OFL 1.1. Webots and its bundled controller and ODE libraries are supplied by the user's installation. The native adapter follows the installed R2027a LiDAR sample and device definitions.

OpenAI Codex assisted with implementation, testing, analysis and writing. The student should perform the native demo, confirm the team’s M1 acceptance criteria and describe their contribution accurately. No commits or remote pushes were made as part of this upgrade. The delivery includes a MANIFEST.sha256 inventory in the project root.
