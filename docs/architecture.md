# System architecture

The robot and the experiment observer run as separate Python controllers. Only the robot controller can send driving commands. The observer never writes robot translation or rotation.

```text
Wheel angles ──→ Odometry ──→ estimated pose ─────────────┐
LiDAR cloud ───→ local hits ─→ world hits ─→ dynamic map  │
                                known layout + inflation  │
                                                        ↓
Target request ──→ parking manager ──→ A* ──→ validated waypoints
                                                     ↓
                              heading and speed controller
                                                     ↓
                              independent scan safety veto
                                                     ↓
                                    two physical wheel motors

Navigation status ─→ robot customData ─→ experiment observer ─→ CSV
Onboard GPS ─→ display only              ↑ true body pose and contacts
Scenario clock ─→ observer ─→ work barrier and decorative target outline
```

## Navigation code

| Module | Responsibility |
| --- | --- |
| config.py | Load project-relative JSON, wheel calibration and timing constants. |
| occupancy_grid.py | Convert coordinates, rasterize and inflate known obstacles, maintain temporary occupancy, validate line segments. |
| astar.py | Search the grid, reconstruct a path, compress collinear points and validate shortcuts. |
| odometry.py | Integrate wheel angles from a known spawn pose. First readings initialize the encoder reference. |
| lidar_processing.py | Filter sensor-local returns, transform using estimated pose and track confirmed cells with expiry. |
| safety.py | Check forward braking distance and the robot’s sweep during rotation. |
| path_follower.py | Convert heading and position error into limited wheel rates. |
| parking_manager.py | Search the selected free bay’s entry, validate the straight into the dock and handle optional fallback. |
| navigation.py | Own mission states and motor setpoints. Inputs are time, encoder readings, a scan and configured start/goal. |
| parking_controller.py | Webots device setup and stepping at 16 ms. Copies navigation status outward. GPS is read by the dashboard only. |
| dashboard.py | Draw map and telemetry with Webots Display at approximately 2.6 Hz and on state changes. |
| data_logger.py | Serialize navigation telemetry. A separate Recorder receives truth from the experiment backend to score runs. |

## States and transitions

| State | Transition |
| --- | --- |
| INITIALIZING | Wait 0.5 s for sensors. Reject invalid or known occupied requests unless fallback is enabled. |
| PLANNING | Select destination, solve the known map, validate the docking segment. A route leads to FOLLOWING_PATH. |
| FOLLOWING_PATH | Follow the next waypoint. A new obstruction on the remaining path or a safety veto enters OBSTACLE_DETECTED. |
| OBSTACLE_DETECTED | Command zero speed and allow 0.4 s for braking and map confirmation. |
| REPLANNING | Search from current encoder pose. A new plan replaces the active waypoints. Planner calls are spaced by at least 0.8 s. |
| WAITING | Hold still and retry every 2 s. Four consecutive unsuccessful planning attempts yield FAILED / NO_PATH. |
| PARKING_ALIGNMENT | Rotate to the requested final yaw, then hold zero while checking both encoders for 0.5 s. |
| PARKED / FAILED | Hold the wheel commands at zero. Red denotes failure, orange denotes blocking or retries, blue denotes active navigation and green confirms the controller’s parked decision. |

A stale LiDAR while navigating or aligning, invalid encoder data or a mission exceeding 115 simulated seconds also stops the robot. Reloading the world starts a fresh controller, map and encoder reference. Check actual Reset Simulation behavior on the desktop.

## What the observer measures

The monitor reads the robot's base customData and true pose without passing measurements back into the navigator. The declared start is passed separately to both the initial world and the odometer. Only the scenario monitor receives deployment coordinates. Its moveable objects are the roadworks Solid and the visual marker. Ground truth on the dashboard is an independent display channel.

The monitor samples contact episodes on every native tick, includes descendant wheel/caster contacts and excludes pavement contact. It pairs telemetry with the body observation at the same simulation timestamp and checks actual body velocity during the terminal hold. Restarting the controller with an existing run ID allocates a new trace. A failed desktop launch creates an attempts row without any motion measurements. The R2027a device definitions, Python bindings and installed cylinder-stack example were used to check the APIs. The contact API defines world-coordinate contact points. [Cyberbotics Supervisor reference](https://cyberbotics.com/doc/reference/supervisor).

## Running on the small GPU

The native robot uses one 360-point laser layer every eight physics ticks. The map image is cached until occupancy changes. The overlay refreshes every 24 ticks and when the state changes. Rendering a dashboard or recording a movie may change wall-clock playback speed. Trial travel times use Webots simulation time.
