# How the robot finds its way

## 1. What the robot knows initially

Imagine tracing the parking court on squared paper. Each 10 cm square is a cell. The southwest floor corner is (−5.4, −4.1) m, +x is east, +y is north and z points up. There are 108 columns and 82 rows. Index (0, 0) is the southwest cell. Divide the distance from the corner by 0.10 and round down to find a cell. Add half a cell when going from an index back to its centre. Coordinates on the upper map edges are outside.

The JSON stores measured scene rectangles, initial stall occupancy, bay dimensions, entry points and final headings. The implementation uses sets of occupied indices. Membership means blocked (1), absence means free (0). Permanent objects and temporary sensor hits have separate sets. A known pose near the entrance initializes the odometer. All subsequent motion estimates come from wheel readings.

## 2. Leave space for the chassis

Planning for a point would let the robot scrape a parked car. A 0.38 m circle encloses the body during turns. We add 0.085 m margin plus half a cell diagonal (about 0.071 m) to the distance used to block centres near a known shape. The same rule covers the floor boundaries. Unknown hits have one additional half-cell-diagonal allowance because a return could lie anywhere inside its cell. The planner works in this enlarged obstacle map. The test checks the centreline and the measured body separately.

## 3. Search with A*

Start at the cell containing the estimated pose. Put it in a priority queue. For each candidate, A* uses **f = g + h**. Here g is the cost already paid and h estimates the distance still needed. Moving one horizontal or vertical cell costs 1. Diagonal movement costs √2. For offsets dx and dy, the octile estimate is max(dx, dy) + (√2 − 1) × min(dx, dy). It gives the exact unobstructed eight-direction distance, so it never overestimates the remaining grid cost.

For example, two cells east and one north require at least one diagonal and one straight move. The estimate is 2.414. The algorithm pops the lowest f, rejects walls, and records a cheaper path and its parent when discovered. A diagonal also requires both neighbouring side cells to be free. This prevents cutting between two touching obstacles. Old queue entries with superseded costs are skipped. Following parent pointers back from the goal recovers the path.

A bay gives the planner a point at its mouth and one final docking line. For P03 they are (1.0, 0.8) and (1.0, 2.24). A* chooses how to get to the first point. The straight into the bay is also checked. Line-of-sight simplification connects the farthest visible path corners using grid traversal that inspects side cells at corner crossings. If the entry or final segment is blocked, the controller waits or fails safely.

## 4. Estimate motion from encoders

Each encoder reports wheel angle in radians. Subtract the previous sample to find how far a wheel turned. With wheel radius r = 0.095 m and centre separation L = 0.42 m:

```text
left distance  = r × change in left angle
right distance = r × change in right angle
centre step    = (right distance + left distance) / 2
heading change = (right distance − left distance) / L
mid heading    = old heading + heading change / 2
new x          = old x + centre step × cos(mid heading)
new y          = old y + centre step × sin(mid heading)
```

Wrap the new heading with atan2(sin θ, cos θ) so angles crossing ±π remain continuous for steering. If each wheel turns one radian, the estimated move is 9.5 cm straight. Equal and opposite displacements rotate the robot. The first readings only initialize the baseline. Tire slip or unequal encoder scales accumulate error because the navigator receives no absolute correction.

## 5. Understand a LiDAR return

The tower is 0.072 m behind the axle, 0.376 m above the origin and unrotated in the robot frame. It has a full 360° horizontal view, one layer, 360 horizontal samples, 0.06–8 m range and a 128 ms period. Native code requests the Webots point cloud, which already supplies Cartesian coordinates in the sensor frame. This avoids guessing left/right beam indices. Positive x is forward, positive y left. For a polar sensor point the equivalent conversion is (range × cos bearing, range × sin bearing).

Subtract 0.072 m from the sensor x to obtain robot-relative forward distance. Rotate the resulting vector by the **estimated** heading and add the estimated position. For example, a return one metre straight ahead of the sensor is 0.928 m ahead of the robot origin. With the robot at (3, 2) facing north this maps to (3, 2.928).

Discard invalid, out-of-range or self-body returns. For online mapping use nearby returns within 2.65 m. Two consecutive scans hitting the same cell confirm it. Hits consistent with the static raster (one-cell tolerance) need no dynamic entry. Refresh confirmed cells when observed, and expire them after 16 s without observations. This avoids erasing a parked car when a temporary obstacle disappears.

## 6. Follow the path and stop in time

Turn toward the next waypoint using normalized heading error and a proportional angular command, limited to 1.05 rad/s. Large errors (over 0.5 rad) command rotation first. For smaller errors, slow with the squared cosine of the error and reduce speed near the waypoint. Cruise is 0.25 m/s, and the final straight is capped at 0.16 m/s. Convert forward speed v and turn rate ω to wheel rates:

```text
left  = (v − ω L/2) / r
right = (v + ω L/2) / r
```

A common scale limits both rates to 8 rad/s without changing their ratio. The motors limit acceleration to 6 rad/s². A front corridor uses ±0.29 m lateral width and measures clearance from the nominal front at x = 0.30 m. The stop threshold includes 0.065 m margin, motion during one scan plus one physics tick, and braking distance v²/(2a), with a = 0.095 × 6 = 0.57 m/s². At 0.25 m/s this threshold is about 0.156 m beyond the nose. A close return within 0.405 m of the centre can veto a turn. These are design estimates; native braking remains to be measured.

On a relevant new occupancy change, the remaining polyline is tested from the current pose. A blocked path or unsafe scan commands zero. Replanning waits briefly and searches again from that estimated pose. If a return is nearby but above the stop threshold, forward speed is capped at 0.12 m/s. A stale scan for over 0.42 s during motion also stops the mission.

## 7. Dock and evaluate

Within 0.032 m of the target centre, align to the bay heading. Once heading error is within 1.8°, send zero speed and require both encoder rates below 0.035 rad/s for 0.5 s. The dashboard turns green on this controller decision. Independent evaluation uses the true position and heading and can reject a green-light run. This occurred in the initial tire configuration.

Position estimation error is the Euclidean distance between estimated and true pose centres. RMSE is the square root of the mean squared error across samples. Heading estimation error uses the wrapped difference. Parking error compares **true pose to requested target**. A small estimated distance-to-go can coexist with a large true parking error.

This is known-map navigation with online obstacle updates. A SLAM system would jointly estimate a map and pose from observations. Our robot starts with a surveyed map and accumulates pose from encoders.
