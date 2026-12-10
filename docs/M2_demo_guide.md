# M2 demonstration guide

## Start and repeat

1. Open Webots R2027a. Choose **File → Open World** and open `worlds/smart_parking.wbt` inside the project. The white and navy robot should appear beside the west gate.
2. Show the Webots console and select **Run in real time**. The robot drives automatically. The first controller message lists its devices.
3. Watch the front chevron as it follows the yellow arrows, turns left and crosses into the green **P03** outline. At the dock the wheels stop, the roof light turns green and the console prints **Parked in P03** with a position.
4. Choose **Reset Simulation** (Ctrl+Shift+T on Linux/Windows), then real-time playback. Confirm the robot returns to the entrance and the stage messages start again. **Reload World** (Ctrl+Shift+R) reopens the saved world and restarts the simulation and controllers from disk.

To open the world paused from the project directory, use

```bash
webots --mode=pause worlds/smart_parking.wbt
```

## What to look for

Approximate times below come from the independent wheel-physics check. Use Webots' simulated clock for the live demonstration.

| Simulated time | Action | What to point out |
| --- | --- | --- |
| 0–1 s | Sensors initialize and the chassis settles | Raised gate, amber status light, white front lamps |
| 1–22 s | Drive east along the central aisle | Both wheel hinges drive forward |
| 22–32 s | Follow the left bend | Outside wheel turns faster, leaving clearance to the adjacent parked cars |
| 32–42 s | Enter P03 and reduce speed | The roof sensor and green target outline remain visible |
| Around 43 s | Confirm parking and hold position | Green roof LED, stationary wheels and parking message |

## Camera and recording

- **Full facility.** Use the saved elevated view for the complete run. **Restore Viewpoint** (Ctrl+Shift+V) returns to its saved position. Switch off object following first if active.
- **Overhead.** Use the 3D view's standard viewpoint menu and select **Top View**. Zoom until the entrance and green target both fit.
- **Following.** Right-click the robot body and choose **Follow Object → Tracking Shot**. Zoom in to see the wheels and roof light. To describe the entire route, use a wide view.
- **Record.** Start paused at the entrance. Use the movie-recording control (**Make Movie…**), choose a destination and recording settings, then play in real time. Let the camera hold on the parked robot for a few seconds, choose **Stop Movie…**, and play the output file to verify it. A 720p or 1080p view keeps the painted IDs legible. Use a desktop screen recorder if you also want the Webots console in frame.

## Desktop acceptance and screenshots

From the project folder on Ubuntu, run

```bash
python3 -B tests/run_webots.py --runs 3 --capture captures
```

The first run uses real-time playback to capture the entrance and parked views. The remaining runs use fast mode. The test adds a separate observer in a temporary project, leaving the presentation world available for normal use. Each successful run prints its measured time, position, heading and maximum tilt. Inspect the two PNGs and the Webots console, then check the manual reset once in the presentation world. See the README for Windows commands.

If the clock stays at zero, click real-time playback. If the clock advances and the robot stays still, look for the initial **M2 ready** line in the console. A Python launch error points to the Python command in Webots Preferences. A missing project asset usually means only the world file was copied. A red robot light means the controller stopped on invalid sensor data or a 65 s timeout.

## Short presentation script

> This is our DA480 milestone-two simulation. The robot starts at the gate and parks in P03. Two independent motors drive the wheels, and a rear ball caster supports the chassis. The controller gets its position and heading from simulated GPS and compass readings. It steers toward a point a short distance ahead on a route we defined. On the bend, the right wheel runs faster than the left. Inside the bay it commands zero speed and checks both encoders before showing the green light. For M3 we plan to estimate pose from wheel motion and use the LiDAR and parking map to plan around obstacles.
