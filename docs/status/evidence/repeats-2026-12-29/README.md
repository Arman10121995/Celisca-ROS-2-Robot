# December 27–28 mission repeats reviewed December 29

The [collector](collect.py) reads the original SSD reports, checks each
successful route's steps and links each gait acquisition or navigation to
its producer result. Run it from the workspace after sourcing
`scripts/ssd_env.sh`. File digests and recorded revisions are included.
This is a scoped audit. It leaves the older release matrix intact.

| Workload | What the reports show |
|---|---|
| [Bumperbot on simple_office](office.json) | At `310fcc02`, Navigation passed 6/6 Gazebo, 3/3 MuJoCo, 3/3 Isaac and 1/1 PyBullet. This round covers cancel, resume and the second goal. |
| [Oomwoo on celisca_floor_1_furniture](vacuum.json) | At `310fcc02`, the Gazebo two-room job stopped 3/3 times at 59.4–59.5% coverage. In the first job the event stream shows repeated cliffs and bumps. The new rear clearance search needs a separate repeat. |
| [Hill Navigation](hills.json) | At `cd7b878a`, footprint clearing on vs off gave A1 3/6 vs 0/6, B2 6/12 vs 4/12, Go2 3/6 vs 3/6, G1 3/6 vs 1/6. Compare the same seed and world within each robot. Some individual combinations still fail. |
| [Multi-leg map acquisition and navigation](terrain.json) | Of 23 acquisitions, 20 succeeded. 18 of those 20 completed navigation, including three flat Gazebo hexapod repeats. The Gazebo centipede failed low and rough relief navigation. The PyBullet centipede on both maps and octopod on rough relief reported interrupted acquisition. Navigation was never attempted in those three runs. |

The gait runs used `b6d5c871` and `310fcc02` working trees. These totals count
individual cases, including repeats. They do not imply every robot and
simulator was exercised on each terrain.

## Hill costmap decision

The [per-run table](hill-table.md) uses the [original analysis](../v4-footprint-clearing-2026-12-27/table.py)
and the [fixed list of goals](../v4-footprint-clearing-2026-12-27/cells.txt).
The two control pairs contributed zero aborted goals in both groups.
In the eight previously aborting pairs, aborted goals dropped from 18 to
9. Across all ten pairs the number of successful missions grew from 8 to
15 out of 30, with zero detected falls in either group. Median minimum
clearance rose from 0.03 m to 0.07 m. This last number is measured against
the saved grid. It cannot establish physical contact counts.

All [four conditions](../v4-footprint-clearing-2026-12-27/README.md)
were met. The main launch now enables clearing when using a generated
terrain manifest. Set `terrain_footprint_clearing:=false` to compare.
The live obstacle layer still runs after the clearing layer.

## Terrain acquisition and recovery

[Five failures](terrain-stops.json) explain the missing pairs. PyBullet
never reported half the feet in contact during the three failed starts.
Peak support was 4/12 and 3/12 for the centipede on low and rough relief,
and 3/8 for the octopod on rough relief. Gazebo's low-relief centipede
recovered only 5/12 contacts after slipping. On rough relief it resumed
but ran out of mission time. The new [stationary foot adjustment](../../../tutorials/multi-leg-gaits.md#use-the-gui)
addresses missing support. Recheck acquisition and navigation separately.

## Vacuum wall contact

The [original fixed push](wall-push.json) measured a closest approach of
174.2 mm with the one-sided wall and 67.5 mm with the two-sided wall.
The minimum permitted center distance is 150 mm. One successful approach
does not establish that the one-sided surface blocks other approaches.
[Rear clearance trials](vacuum-recovery.json) used the earlier mesh
without the new wall bases.

The next version adds a narrow collision box along the base of each
floor-height wall panel for Gazebo Oomwoo on `celisca_floor_1_furniture`.
Openings and the original meshes stay in place. Require three fixed pushes
from (−6.26, 5.3) facing north before the next three two-room runs.
Keep push outcomes separate from cleaning coverage.

## December 29 contact repeats

[The new run records](contact-repeats.json) come from `1a54a44c`.
PyBullet completed both phases with the low-relief hexapod and the
rough-relief octopod. The low-relief octopod and centipede lost support
while adjusting. The rough-relief centipede lost support during recovery.
All three stopped during acquisition. The next change holds every joint
target through a contact loss shorter than 80 ms. Zero contacts still
stop the adjustment immediately.

The third [rear clearance repeat](vacuum-recovery.json) produced no report.
The first SLAM push held 174.2 mm. The second launch failed
to spawn the robot from robot_description and produced no odometry.
The gate stopped the batch before the third push or any cleaning runs.

## December 30 contact audit

[Seven gait pairs](stance-dec30.json) included five successful acquisitions
and three completed navigation missions. Gazebo centipede passed rough
relief. Its low-relief navigation and PyBullet octopod low-relief navigation
timed out. PyBullet hexapod passed low relief and octopod passed rough
relief. The PyBullet centipede stopped on support loss in both acquisitions.
A bounded per-foot adjustment now shares load during centipede stance.

**Correction to the wall results.** Both December 29 and December 30
push launches loaded `robot_lab_world_371548d074f8_celisca_floor_1_furniture.world`.
It contained zero wall-base boxes. The earlier 174.2 mm result and the
[later crossing](guarded-dec30.json) both used the original collision
geometry. Only Display forwarded the staged world. The launch now
forwards it to active Gazebo modes as well. Check the actual simulator
world file before attributing results to wall reinforcement.

## December 30 staged world and gait trim

[All three wall pushes](staged-dec30.json) passed with the staged wall bases.
[All three room runs](trim-rooms-dec30.json) remained at zero coverage. The
Gazebo controller manager timed out after five seconds in each launch.
The bags contain reverse and turn commands but ground truth stayed at
(0.35, 1.17) m. Controller spawners now allow 60 seconds for the switch
and 90 seconds for its reply. Repeat the room run before judging coverage.

The same report records four centipede acquisition and navigation pairs.
Only Gazebo rough relief passed both stages. Gazebo low relief navigation
timed out. PyBullet low relief lacked support and rough relief exhausted recovery.

[Activation retry](activation4-startup.json) at `ea0983b7` activated both
controllers. The joint state broadcaster took 7.41 seconds. Oomwoo moved
1.06 m from the dock after starting the two-room plan. Reading the live
SQLite bag interrupted recording. The recorder restarted in `resumed.bag`
after a gap. The position sample came directly from `/odom/ground_truth`.
This establishes startup and movement only. Full coverage remains open.

## December 31 vacuum timeout

The [resumed recording](activation4-timeout.json) advanced 298.3 simulation
seconds in 3,495 wall seconds, about 0.085× real time. The one-hour launch
limit expired before the two-room mission produced a coverage report.
The next trial selects a 5 ms integration step only for Oomwoo on Gazebo
`celisca_floor_1_furniture` when no physics profile is authored.
Keep all wall bases and require three successful wall pushes before cleaning.

## December 31 wall checks

All three [5 ms pushes](step5-dec31.json) reached the wall. The nearest
centre distances were 0.1713, 0.1777 and 0.1713 m against the original
0.150 m minimum. Each launch loaded 4,349 wall bases. The median real-time
factor rose from [0.089](staged-dec30.json) to 0.426 (4.8×) on this SLAM
push test. This measures neither room coverage nor docking.

## Two-room cleaning at 5 ms

[Run 1](rooms-dec31.json) completed at 02:41 CET on December 31. Oomwoo
covered 94.0% (36.54 m²), drove 349.3 m and finished charging. The measured
return was 0.0641 m and 1.32° from the dock. The job reports 14 skipped
segments. The first run meets the 85%, 0.10 m and 10° criteria. Two repeats
are required for the round.

Use `python3 docs/status/evidence/repeats-2026-12-29/collect_rooms.py`
after sourcing the SSD settings to collect the finished runs. Only final
job files with recorded exits count. The progress snapshots are excluded.

## Centipede foot adjustment

The last PyBullet low-relief stance sample recorded force on only the
second left and fifth right feet, about 40 N each. The controller stopped
on insufficient support. A 20 ms seating update lowers an unloaded foot
by 0.10 mm, smaller than the 0.15 mm walking IK tolerance. The new
stationary centipede adjustment requests 0.02 mm precision so an individual
increment can be resolved. Support, tilt, body contact, travel and speed
limits stay active. The effect on terrain missions still needs measurement.

### December 31 completed repeats

[Centipede](precision-dec31.json) at revision 2997c012 completed Gazebo
acquisition and one settled native goal each in gait_low_relief_room
and gait_rough_relief_room. Both PyBullet acquisitions exhausted recovery
on the 80 ms terrain support guard. Neither reached navigation.

[Oomwoo on Gazebo](rooms-dec31.json) cleaned rooms 5 and 4 of
celisca_floor_1_furniture with 5 ms physics. Runs 1 and 3 reached charging
at 94.0% and 92.6% coverage with 6.4 and 3.0 cm position error. Run 2
cleaned 90.2% but stopped 2.50 m from the dock. Its four no-motion stops
were separated by 278, 592 and 224 seconds of wall time. The previous
counter accumulated all stalls until the job ended or a user resumed.

The next round resets the local count between cleaning stalls at least
1 m apart. Three recoveries remain available at one obstacle, with eight
overall before operator intervention. Recheck all three room runs, including
charging, ground-truth dock error and skipped segments.

### December 31 bounded recovery round

[All three Gazebo runs](rooms-stall-local-dec31.json) of Oomwoo on
`celisca_floor_1_furniture` used 5 ms physics, the saved map and ideal
segmentation. Revision `65470863` selected rooms 5 then 4 by interior
points, with edge cleaning. All returned to charging above 85% coverage
and within 10 cm and 10 degrees of the dock. Final truth was at most
20 ms old.

| Run | Cleaned | Skipped segments | Travel | Dock error | Heading error | No-motion retries |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 95.0% | 11 | 314.8 m | 3.87 cm | −1.43° | 1 |
| 2 | 92.5% | 13 | 387.2 m | 4.81 cm | +0.59° | 2 |
| 3 | 94.7% | 16 | 351.6 m | 5.07 cm | −0.83° | 0 |

Counts use the launch log's “trying to free itself” messages. None needed
a fourth recovery. This measures mission repeatability without establishing
whether the previous run 2 would have recovered under the new budget.

### January 2 centipede entry

[Both PyBullet acquisitions](entry-jan02.json) exhausted recovery and
stopped on the 80 ms support guard after the half-cycle entry change.
Neither reached navigation. In low relief the recorded state went from
six supporting feet at 3.554 simulated seconds to four at 4.019 and one
during recovery at 4.331. The 25 preflight tests passed.

The next trial models compliant contact at the twelve foot spheres only
on those two PyBullet maps. The assumed stiffness is 8,000 N/m and the
damping is 90 N·s/m. The flat fixture, joint limits, tilt and body checks,
instantaneous force readings and recovery budget are unchanged.
