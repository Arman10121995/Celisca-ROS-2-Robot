# Mobile Fetch on MuJoCo, January 2

Revision `4d504b45` with [source and artifact hashes](sources.json).
The GUI autofill and profile checks passed (14 tests). The missions ran
headless through the launch stack with experimental assets enabled.

| Map | Mode | Result |
|---|---|---|
| nav_empty | [Localization](loc.json) | Passed. 11.2 mm error before reset and 6.7 mm after driving again |
| nav_empty | [SLAM](slam.json) | Passed. Four map updates after reset |
| nav_empty | [3D SLAM](3d_slam.json) | Passed. Three map and three cloud updates after reset |
| nav_obstacle | [Navigation](nav.json) | Failed at the near-wall goal |

All three empty-room runs checked forward and reverse travel, both turns,
command loss, reset, and resumed drive. These short checks do not establish
whole-map coverage or loaded travel.

On seed 1 the A* and regulated pure pursuit run stopped 0.56 simulated
seconds after cancel. The resumed goal settled 0.064 m from target.
Goal B aborted 0.441 m away after repeated collision warnings. The
2.50 × 0.64 m conservative test rectangle had 0.255 m clearance at 90°
at (−7.925, 1.525). The test requested the approach bearing of about 129°.
That rotated the forward extension into the wall. The next run keeps both
coordinates, scores heading at the best fitting axis and uses a differential
state lattice to plan with the robot's oriented outline. Changing both
means a future success would not isolate their individual contributions.
Keep the arm at Home and the costmap footprint unchanged.
