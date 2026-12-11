# Record the 1–2 minute demonstration

**Recording status.** The bundled charts come from an independent dynamics rig. A native movie and native screenshots could not be captured in the development sandbox. The following sequence records the real scene on your desktop.

## Before recording

1. Extract the full project. Open a terminal in the folder containing `worlds`. Use Webots R2027a with Python available to its controller launcher.
2. Run `python3 -B tests/run_suite.py webots`. On Windows use `python` instead. Read the native attempts CSV, run-summary data and console. A controller “PARKED” decision still needs the independent pose and collision checks.
3. To save stills, run `python3 -B scenarios/launch.py B --capture captures/B`. Wait for the evaluation message after parking, then close Webots. Inspect `captures/B/entrance.png` and `terminal.png`.
4. Open the default demo paused with `webots --mode=pause worlds/smart_parking.wbt`, or open the same world through **File → Open World**. It uses B at trial 0. The green outline should surround P03. Show the **navigation map** Display overlay via the Webots overlays/device menu if hidden. Turn off unnecessary debugging overlays.
5. Use the wide saved view first. **Top View** shows the route geometry. Select the robot and choose **Follow Object → Tracking Shot** for a second take. **Restore Viewpoint** (Ctrl+Shift+V) restores the original angle. Test **Reset Simulation** (Ctrl+Shift+T) from the parked state and watch for a fresh INITIALIZING message and an empty trajectory. Reload the saved world (Ctrl+Shift+R) to restart from disk.
6. Use **Make Movie…** in Webots, select a writable output file, 720p or 1080p and real-time playback. Press Play, allow a few seconds at the end, choose **Stop Movie…**, and review the saved file. A desktop screen recorder can include the console or a chart window. Use the same scenario for any second take.

## Shot list for about 80 seconds

| Video time | Picture and narration |
| --- | --- |
| 0–10 s | Hold the wide entrance view. Point to P03 and explain that only the site map, target and initial pose are given. |
| 10–22 s | Start playback. Show the initial green A* route. The small square marks the start, the target circle marks the dock, and the robot marker uses encoders. |
| 22–39 s | Show the orange works barrier. Point out newly observed cells, a zero motor command/state change, the old dashed route and the replacement green route. Pause briefly on the map if the stop is quick. |
| 39–60 s | Follow the robot around the obstruction and into the bay. Show its alignment and green roof LED. Use your actual Webots clock for native run time. |
| 60–80 s | Show a labeled error or before/after chart and the correctly stopped D case if time allows. Give the backend, counts and thresholds aloud. |

In the shipped B0 independent trace the obstacle was scheduled for 6.4 s and the robot declared parking at about 41.2 simulated seconds. Use this as a rehearsal guide. The video timings include narration, pauses and the results shot. If you speed up playback, label the speed and retain the simulated completion time.

## Read the display

Dark cells are known objects. Pale gray marks safety inflation, orange marks confirmed new hits, green marks the active path, and dashed red shows the original path after replanning. Blue is the encoder-estimated trail. Purple is display-only GPS. A faint or hidden second trail can mean the two nearly coincide. The lower panel reports state, target, time, estimated pose, commanded speed, front clearance, replans and reference position error.

## If something goes wrong

- **No window opens.** Run the launch command in a logged-in desktop terminal. The sandbox reproduced Qt display denial even with no rendering. Changing display permissions is unnecessary.
- **The clock runs but the robot stays still.** Read the first controller error. Check the configured Python command, that all folders were extracted and that the device names match ParkingRobot.proto.
- **Red LED.** Read the reason. NO_PATH is the expected outcome for D. STALE_LIDAR means the controller missed fresh scan data. An unavailable occupied target requires a different target or the automatic fallback option.
- **It announces parking but fails the test.** Compare true parking error, heading, rest and contacts in the summary. A green LED only records what the onboard estimate concluded.
- **A native run performs differently.** Keep the failed native artifacts. Inspect the recorded plan, trace and contacts, then reproduce it with the same scenario/trial. Report native and independent-rig measurements in separate groups.
