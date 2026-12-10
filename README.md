# Smart Parking Robot · DA480 M2

A miniature autonomous parking demonstration for **DA480 — Build a Smart Physical Robot**. A two-wheel robot enters from the west, follows a marked aisle, curves left into the green P03 bay and stops. M2 demonstrates physical motion and repeatable docking on a known course. The existing lot, wheel encoders and LiDAR are available for M3.

![Elevated geometry preview of the eight-bay parking court, entrance robot and green P03 dock](docs/geometry_preview.jpg)

*Independent render from the project geometry and saved camera. Live Webots lighting and materials still need desktop inspection.*

## Open the simulation

Use **Webots R2027a** and a Python 3 interpreter available to Webots. Python 3.14.4 loaded the release's native controller library on Ubuntu. The controller uses the standard library and the Webots-supplied `controller` module. There are no pip requirements.

From the project directory on Linux, run

```bash
webots --mode=realtime worlds/smart_parking.wbt
```

Alternatively, launch Webots, choose **File → Open World**, select `worlds/smart_parking.wbt`, and click **Run in real time** if paused. Keep the whole project folder together. Webots finds the controller by its directory and filename.

## How the robot works

The white upper shell covers a navy deck and charcoal lower frame. The two driven wheels turn about parallel hinges, with a freely rotating ball caster supporting the rear. The front has white lamps and a forward chevron. A LiDAR tower and circular status light sit on top.

| Device names in the PROTO | Purpose |
| --- | --- |
| `left wheel motor`, `right wheel motor` | Apply torque to separate wheel hinges. Positive wheel speed drives forward. |
| `left wheel sensor`, `right wheel sensor` | Measure wheel angle in radians. Changes between samples confirm when both wheels have stopped. |
| `gps`, `compass` | Supply simulation position and north direction for M2 steering. |
| `lidar` | Single-layer, 360-sample horizontal scan with an 8 m range. The device is present and scans are disabled during M2. |
| `status` | Amber while driving, green after parking and red on a sensor fault or timeout. |

The robot samples its sensors every 16 ms. It aims 28 cm ahead along a predefined straight line, a quarter circle and a final straight line. A lookahead point to its left makes the right wheel turn faster. This approach is called **pure pursuit**. Motor acceleration limits smooth the speed changes. Cruise speed is 0.215 m/s and bend speed is 0.155 m/s.

Within 3.5 cm of the destination the controller commands both motors to zero. It waits for both encoders to measure less than 0.03 rad/s for half a second, turns the light green and prints the parking position. The normal demo uses a Webots `Robot` controller. Wheel torques and ground contact produce the motion.

**M2 assumption.** The GPS and compass give the controller an ideal simulation pose. Wheel encoders confirm the stop. The route and target are chosen in advance. An object placed in the aisle can obstruct the robot because M2 has no obstacle-avoidance behavior.

## Project files

```text
worlds/smart_parking.wbt                 Layout, collisions, lighting and camera
protos/ParkingRobot.proto                Chassis, joints and devices
protos/ParkedCar.proto, CarWheel.proto   Reusable painted vehicles
protos/EntrySign.proto, Bollard.proto,
       Planter.proto                     Reusable site furniture
assets/court.jpg, entry.png              Local surface artwork
controllers/parking_controller/
    parking_controller.py                Webots devices and demo lifecycle
    config.py                            Target, turn radius and dimensions
    route.py                             Fixed-route steering law
docs/environment_layout.md               Geometry and coordinate reference
docs/M2_demo_guide.md                    Reset, views, capture and presentation
docs/geometry_preview.jpg                Independent geometry render
tests/test_route.py                      Three portable steering checks
tests/run_webots.py, tests/observer/     Desktop physics acceptance check
requirements.txt, .gitignore             Dependency and generated-file notes
```

## Verification

From the project directory, run the portable tests and then the desktop Webots check.

```bash
python3 -B -m unittest discover -s tests -v
python3 -B tests/run_webots.py --runs 3 --capture captures
```

The second command launches three fresh instances in sequence, using temporary copies of the demo with an additional test-only Supervisor. It observes the start, aisle crossing, contacts, tilt, docking pose and one second of rest after the robot's own parking confirmation. The first successful capture run saves actual Webots views as `captures/entrance.png` and `captures/parked.png`. Use a fresh output directory to retain older captures. Allow up to four minutes of wall-clock time per instance. Check the Webots console for asset or parsing messages as well as the runner's result.

| Check performed during development | Result |
| --- | --- |
| R2027a installation and Python native library | Release marker confirmed. Robot, motor, encoder, GPS, compass, LiDAR, LED and Supervisor bindings imported using the installed Python 3.14.4. |
| Static scene and assets | An independent reader expanded all six PROTOs using installed R2027a field definitions, resolved local textures and produced the geometry preview. Camera framing and vehicle lights were adjusted after inspection. |
| Portable steering tests | All three passed with nominal and perturbed starting poses. |
| Independent rigid-body tests | Three runs using the installed Webots ODE library, reconstructed body, wheel and caster dynamics, static collision bounds and a device adapter running the production controller. With lateral offsets of 0 and ±3 cm, all three confirmed parking at 42.5 s, about (1.000, 2.206) m with a heading of 89.88°. No obstacle contacts occurred. Stops persisted to 47 s. |
| Live Webots acceptance | Pending. The sandbox denied the desktop connection for both X11 and Wayland before world loading. Live device startup, the native world parser, reset, screenshot export and Windows execution need a desktop run. |

## Windows sharing

Zip the entire **Smart_Parking_Robot** directory, transfer it, and extract it before opening the world. On a computer with Webots R2027a and Python 3, use **File → Open World** as above. If Webots cannot find Python, select that computer's installed `python.exe` in Webots Preferences under the Python command setting. The project contains relative paths and both textures. No source edits or external model downloads are required by the project.

If Webots and Python are on PATH, these PowerShell commands run from the extracted project folder.

```powershell
webots --mode=realtime .\worlds\smart_parking.wbt
python -B -m unittest discover -s tests -v
python -B tests\run_webots.py --runs 3 --capture captures
```

The runner also accepts `--webots "full path to webots.exe"`.

## M3 extension points

1. Integrate wheel angle increments using the existing wheel radius and axle track to estimate position and heading.
2. Enable LiDAR scans, transform readings from the sensor frame, and represent the documented lot and obstacles in a grid.
3. Feed a planned path to a steering controller, then add obstacle detection and replanning. Keep simulation GPS for independent evaluation.
4. Compare estimated and reference poses and record the final 1–2 minute demonstration.

## Assets and assistance

The robot, cars, furniture, geometry and texture artwork were created for this submission. No separate redistribution license has been assigned to these original project files. The signs and ground graphics contain rasterized Lato lettering by Łukasz Dziedzic, distributed as a font under the SIL Open Font License 1.1. All lettering is baked into the images. The installed Webots samples and base-node definitions supplied the syntax references. Webots, its controller bindings and ODE are supplied by the recipient's Webots installation.

OpenAI Codex assisted with scene design, modeling, controller implementation, documentation and testing. The student should run the live demonstration and explain the choices and test boundaries in their own words.
