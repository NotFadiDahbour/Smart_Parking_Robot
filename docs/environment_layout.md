# Parking court geometry

All dimensions are in metres. The origin lies at pavement height in the centre of the lot. Webots uses east–north–up coordinates. **+X** points east along the entry lane, **+Y** north into P03 and **+Z** up. Heading is measured counterclockwise from east. The robot's local +X is its front, local +Y is its left, and the robot origin is below the midpoint of its drive axle at ground level.

## Driving surface and bays

The slab covers x = −5.40 to +5.40 and y = −4.10 to +4.10. Each painted bay is 1.70 m wide and 2.43 m deep. North bays extend from y = 1.05 to 3.48. South bays extend from y = −3.48 to −1.05. The central aisle between the painted mouths is **2.10 m** wide. Each bay below extends 0.85 m either side of its centre x.

| Centre x | North row (centre y = 2.265) | South row (centre y = −2.265) |
| ---: | --- | --- |
| −3.00 | P01 · rust car | P05 · free |
| −1.00 | P02 · pearl car | P06 · blue car |
| +1.00 | **P03 · target** | P07 · free |
| +3.00 | P04 · teal car | P08 · sand car |

The entry opening is on the west edge, between y = −1.055 and +1.055. The robot starts at **(−4.68, 0, 0.002)**, pointing east. The 2 mm drop lets the wheels settle onto the floor. The robot's maximum visual envelope is about 0.60 m long and 0.47 m wide. A conservative 0.38 m radius disc encloses it while turning.

## Route and clearance

| Route feature | Geometry |
| --- | --- |
| Entry straight | Travel east on y = 0 from x = −4.68 to x = 0.24. |
| Left turn | Radius 0.76 about (0.24, 0.76). Ends facing north at (1.00, 0.76). |
| Docking straight | Advance north on x = 1.00 toward (1.00, 2.24). Stop threshold 0.035 m. |

The nominal centreline is about 7.59 m long. It curves before reaching the bay mouth. At the docking centre, the 0.38 m envelope leaves about 0.47 m to either side stripe. The nearest parked-car collision boxes beside P03 have inner faces at x = −0.545 and +2.545. Those margins accommodate the small tracking deviations of the steering controller.

## Fixed obstacles

| Object | Centre positions and dimensions |
| --- | --- |
| Parked cars | At each occupied bay's x with y = +2.46 or −2.46. Each collision box is 0.91 wide in x, 1.97 long in y and 0.72 high. North-row cars face south, south-row cars face north. |
| Wheel stops | One per bay at its centre x, y = ±3.55. Each is 0.90 × 0.13 × 0.096. |
| North and south curbs | (0, ±3.94), each 10.54 × 0.17 × 0.14. |
| East curb | (5.20, 0), 0.17 × 7.72 × 0.14. |
| Split west curb | (−5.20, ±2.46), each 0.17 × 2.81 × 0.14. |
| Bollards | (−5.02, ±0.93), (−4.08, 0.93), (+4.72, ±0.72). Collision radius 0.078, height 0.316. |
| Raised gate | Base at (−4.12, −1.06), collision box 0.20 × 0.22 × 0.56. Its blade is decorative and stays raised. |
| SMART PARKING sign | Post at (−4.55, 1.89), cross-section 0.10 × 0.13. Sign box centred at z = 0.86, size 1.55 × 0.13 × 0.45. |

The tree planters, light poles and small green/red occupancy markers are visual scenery outside the driving route. The red/green markers describe the initial occupancy. They are fixed. The robot carries the active status light. The asphalt, stripes, arrows and IDs share one texture on the pavement face to prevent paint flicker. They add no bumps or collision geometry.

## Robot parameters for M3

The wheel radius is 0.095 m and wheel centres are at (0, ±0.21, 0.095) in the robot frame. The track width is 0.42 m. The rear ball caster has radius 0.042 m and centre (−0.203, 0, 0.042). The chassis mass is 2.90 kg, each wheel is 0.13 kg and the caster is 0.04 kg. The chassis centre of mass is 5 cm behind the axle. The LiDAR scan origin is (−0.072, 0, 0.376) in the same frame. Scan range is 0.06–8 m. Account for this offset when projecting hits onto the M3 map.

Change physical placements in the world, reusable geometry in the PROTOs and route constants in the controller configuration. The pavement image contains the painted layout. Moving a bay requires updating the paint and these coordinates together.
