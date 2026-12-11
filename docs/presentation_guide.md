# Explain the M3 contribution

## A short opening

“I built the simulation part of our DA480 parking robot project. In M2 the robot followed a prepared curve using simulated GPS and a compass. In M3 it starts with the parking layout and a known entrance pose. A* searches for a path with enough room for the robot. Wheel encoders estimate its movement, and a horizontal LiDAR looks for obstacles. If new observations block the path, the robot stops and searches again. An independent observer checks whether it really finished inside the target bay.”

## Show the mechanism

1. Point out the actual wheel motors, axle and rear caster. Explain that different wheel speeds make the robot turn.
2. Identify the static map, inflated boundaries and initial target. The only fixed final movement is the bay-specific straight entry. The approach through the lot is searched.
3. Introduce the scenario B roadworks. Its position is known to the experiment monitor. The robot controller receives scan points and encoder readings only for navigation.
4. Point to the original and updated routes. The dynamic layer holds confirmed hits temporarily. Sensor-based braking can stop the motors even before the map has enough evidence for a plan change.
5. At P03, show alignment and the green light. Describe the independent acceptance check and compare the estimated trail with the reference trajectory.
6. State the source of the numbers on screen. In the final independent comparison the original contact model achieved 2/11 feasible parks and the revised one 11/11. Both had zero measured obstacle contacts and passed the separate closure test. Native desktop runs and physical robot runs are distinct evidence.

## Questions an instructor might ask

| Question | Answer |
| --- | --- |
| Why can’t the robot pass through a diagonal gap? | Both side cells must be free during an A* diagonal. The grid already includes a circular swept footprint and margin. The shortcut checker also visits adjacent cells at grid corners. |
| Why use an octile heuristic? | Straight moves cost 1 and diagonals cost √2. Octile distance is the shortest unobstructed cost for these moves and stays optimistic in a cluttered map. |
| How do you know your pose? | The start is configured. Left and right wheel-angle increments update forward distance and heading. I use the midpoint heading when updating x and y. |
| Is this SLAM? | We already have the static map. Wheel motion estimates pose, and LiDAR adds online obstacles. There is no joint map-and-pose estimator or loop closure. |
| Can GPS quietly fix a bad estimate? | The native dashboard reads GPS just to draw a purple reference. The observer obtains true pose for testing. Neither channel is an input to the mission state machine. |
| Why did the original robot sometimes announce success in the wrong place? | Wheel rotation can disagree with body motion during turns. The controller trusts encoders. The evaluator checks the actual body against the docking pose. |
| What improved and how was it tested? | The collision geometry of the simulated tire uses a narrower central contact band. The visible tire, wheel spacing, motor settings, scenarios and navigation logic were held fixed. Mean true parking error fell from 25.60 cm to 6.84 cm in the independent rig. This is a simulation-model finding. |
| What if every route is blocked? | It waits with zero motor commands, retries at controlled intervals and finally reports NO_PATH. A safely stopped D result is excluded from the parking-success denominator. |
| Is occupancy measured for every space? | The initial five occupied bays come from the surveyed layout. Scan hits update obstacle cells. A request for an occupied bay can fall back to the shortest reachable available option. |
| What is the biggest remaining risk? | Encoder drift, especially with scale error or slip, and missing low objects below the scan plane. E reached about 14.2 cm true parking error, close to the proposed 15 cm limit. Native validation must also establish actual Webots performance. |

## Team handoff

Use the video guide to capture a real run. Replace any presentation placeholders for native metrics with your actual native summary, verify the team’s M1 criteria and attribute each contributor’s work accurately. Keep physical robot results in a separate table. For GitHub, commit the M3 source, docs and chosen evaluation artifacts under the team’s normal workflow once approved. There is no remote publication or commit in this delivery.
