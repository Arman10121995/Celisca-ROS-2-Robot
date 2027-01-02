# Current Robot Lab status

January 2 Claude: **R5.2 getting up beside obstacles, on stairs and on slopes is measured offline.** In 40 falls per place in a
hand-stepped MuJoCo scene the Go2 stood up every time in all six places. The G1 stood up from 40 falls on the open floor, 37 beside a wall,
30 in a corner, 32 beside a block, 25 on stairs and 7 on slopes of 10 degrees or more. A slightly different pose before every attempt brought
178 instead of 174 of 240 unseen falls, which can be chance, but more first attempts succeed on flat ground. 48 live falls of the G1 with and
without the change and 18 of the Go2 are queued; slopes stay a limit of the G1's get-up policy
([results and rules](evidence/r52-get-up-obstacles-2027-01-02/README.md)).

January 2 Claude: **R10.3 one of three group flights passed, and the cause of the failures is found.** Three drones flew every group mode,
the loss of a member and the loss of the operator without a fault once. Before that, two drones came within 1.72 m, and four drones were never
ready for takeoff. A PX4 plugin for video streams floods Gazebo's discovery with about 18,000 packets per second, so PX4 gets its
inertial data late. Sessions now start without that plugin. Six flights with the repair are queued
([results](evidence/v7-aerial-swarm-2027-01-02/README.md#results)). GitHub's checks of `1773e672` passed.

January 2 Claude: **V5 the Iris flew 24 of 28 installed worlds on MuJoCo.** Every landing was within 7 cm of the goal and at least
0.68 m from obstacles. Three failures have one cause: the flat gear rocked on large floor triangles, and PX4 rightly refused to take
off. Four balls in the gear cure this offline. In `simple_box` the walls were only drawn, so the planner flew towards them; they now
have a collision shape. Eight flights with the repairs are queued
([results](evidence/v5-iris-mujoco-worlds-2027-01-02/README.md#results)). GitHub's checks of `caca878e` and `baa6995d` passed.

January 2 Claude: **R12 ANYmal: a new training is queued.** Its present policy `anymal_walk_r2` passes the Isaac drive check in
2 of 3 runs and walks at two thirds of its standing height. New measurement: it stands still uphill and across on 15° and runs
downhill at up to 1.6 times the command. The next run (r4) starts from scratch with the recipe that worked for the B2: gait
reward, landing penalty, mirror loss, hills up to 25°, and the height reward at -40 instead of -10. It replaces r2 only if five
rules hold, among them all four drive checks ([rules](evidence/r12-anymal-r4-2027-01-02/README.md)). Nothing is trained yet.

January 2 Claude: **R12 B2 run r7 meets all seven training rules.** With the landing penalty measured downwards, the fastest 1 % of landings
drop from 2.9 to 1.1 m/s. The robot follows 0.2 m/s, climbs 15° and never fell in 648 starts
([result](evidence/r12-b2-world-landing-2027-01-02/README.md#results)). It is not deployed: 48 missions against the current policy decide and are queued.
The trainer now has `--history` and `--critic-velocity`, which Valkyrie's queued run r7 uses. GitHub's repaired daily full run passes.

January 2 Claude: **R12 Valkyrie's policy can only partly know its own speed.** Read from a single observation, the speed is off by 0.20 m/s (run r5) and
0.07 m/s (r6) when the robot is told to stand; with the last 15 observations by 0.09 and 0.04 m/s. Missing earlier observations
therefore explain only part of the drift of 0.50 and 0.26 m/s ([measurement](evidence/r12-valkyrie-walk-2026-12-26/README.md#can-the-policy-know-its-speed)).
A seventh run with 15 observations, and with the true speed for the critic only, is prepared with fixed rules. It starts after the B2's current training.

January 2 Claude: **R12 Valkyrie's two further trainings still miss the speed limits; no walking policy is added.** Neither policy fell in the
nine 10 s commands. The first (r5) misses three of them and the last (r6) four: it backs up at 0.27 m/s when told to stand and turns at 0.28 rad/s
instead of 0.5 ([results](evidence/r12-valkyrie-walk-2026-12-26/README.md#results-january-2)). Next it is checked whether the policy can know its own
speed from what it observes. **V13 GitHub's daily full test run is repaired.** It failed on each of the last six days at least. All 18 failures
of January 2 come from a missing writable runtime folder, which the run on each push sets; the next daily run will show whether anything else is left.

January 2 Claude: **R12/V4 The Go2's repeats with the settings in use: 21 of 23 missions pass, as before.** 20 ran on flat
ground on four simulators, where the sidestep turned out to be off by design, and 3 on PyBullet's 15° hills, where the robot
used it at every goal ([results](evidence/r12-go2-sidestep-flat-2027-01-02/README.md#results)). One miss is the known goal
0.30 m from a block on Gazebo, where the robot fits only along the block. A turn before the last step is written and will be
measured in [its own round](evidence/v13-go2-goal-beside-block-2027-01-02/README.md). The other ended 0.268 m from a hill goal
because of localization error. The support matrix now has 659 of 686 cells passed.

January 2 Claude: **R12/V4 The A1 plans its routes with the Go2's wider clearance; all 22 missions pass.** Without it 21 of the same 22 pass
([results](evidence/r12-a1-route-clearance-2027-01-01/README.md#results)). Eleven ran on MuJoCo, eight on Isaac and three on PyBullet, on both hill maps and
the obstacle course. The gain is one mission, where the robot used to stop in front of a block and give its goal up. It still passes blocks about as
closely as before.

January 2 Claude: **R5.3 The Berkeley Humanoid Lite starts to walk with softer holding gains; the live round is queued.** One of 17 walk starts
fell in December without a known cause. Offline, the gains that hold the robot before the policy takes over make its legs sway when joint states
arrive a few milliseconds late, and the policy cannot always catch that. With delays of 0 to 5 ms, 23 of 50 offline starts fell before and 1 of 50
now. Forty live starts and six turns [decide whether the new gains stay](evidence/r53-bhl-start-sway-2027-01-02/README.md).

January 2 Claude: **R5.7 The 2F-140 now carries parts upright and without sudden starts; the rounds are queued.** Two causes were found for the
boxes and arches it puts down askew on PyBullet. On detours the planner leaned the hand by 21 to 23 degrees, and at a sudden start a box turns
7 degrees in its narrow grip. The hand now leans at most 5 degrees and the loaded moves speed up over half a second. Sixteen cases, six of them on the
other simulators, [decide whether this stays](evidence/r57-gentle-carry-2027-01-02/README.md).

January 2 Claude: **R12/V4 The B2 keeps its walking speed; 23 of 24 missions pass with it.** With 0.6 instead of 0.5 m/s, 21 pass
([results](evidence/r12-b2-walking-speed-2027-01-02/README.md#results)). The faster command cures the one miss, where the robot stood still on a gentle downhill
slope. But the B2 cannot turn faster than about 0.95 rad/s, so it walks wider circles, missed two goals by 3 cm or less and fell once while
circling a third. All 12 hill missions on MuJoCo and Isaac pass at the present speed. The next B2 training works on slow commands.

January 2 Claude: **R10.3 formations of three and four drones can now form.** An offline simulation of the aerial swarm showed two faults.
From the automatic spawn positions, three or four drones had to change places and blocked each other for good. After the loss of one drone
(`loss_policy: replan`), the others never reached their new slots, which lay too close to the lost drone. Each drone now takes the slot that
fits its place, and the formation moves clear of a lost drone. In the simulation every formation settles and no two drones come closer than
2.4 m, from the spawn grid and from 120 random starts. Two-drone flights were not affected. Flights with three and four drones follow.

January 2 Claude: **V13 native MuJoCo robots now touch mesh worlds.** In the native plant, robots passed through mesh walls, mesh furniture and
raised mesh floors, because MuJoCo drops that collision without a message when the world is attached to the robot. Barkour v0 and Cassie also
fell through the ground of such worlds. All 48 floating robots fell through a raised mesh floor before; 2 do now. Limit: feet up to
about 3 cm thick can still sink into a raised mesh floor. This replaces the native-plant limit in the entry below. No recorded run used the
native plant in a mesh world ([evidence](evidence/mujoco-box-contact-2027-01-02/README.md)).

January 2 Claude: **V13 boxes no longer pass through MuJoCo mesh worlds.** Robots and objects with box shapes fell through mesh floors (54 of
54 drops) and drove through mesh walls (60 of 70). MuJoCo notices a box only within 1 mm of a mesh surface. Each box now has a hidden convex
copy for these contacts, and all of the same tests pass. Two limits stay: a 2 cm thin plate still falls through a mesh floor, and the native
MuJoCo plant does not have the fix. No recorded result depended on this ([evidence](evidence/mujoco-box-contact-2027-01-02/README.md)).

January 2 Claude: **V13 the MuJoCo worlds load on any computer.** Seventeen checked-in MuJoCo worlds named their meshes by the path on
this computer. They now use paths relative to the world or `package://`, and compile to the same models as before. The test that checks this
was the last one outside the CI tiers; it runs in the physics tier now.

January 2 Claude: **R5.11 the PX4 Iris on MuJoCo now loads every installed world.** It used to read world files without resolving their
asset paths, so 18 of the 26 worlds with meshes or height maps did not load, and the CELISCA rooms were solid blocks. It now loads them as the
lab's MuJoCo simulator does. Box shapes fall through MuJoCo's thin mesh floors, so the vehicle uses convex meshes of the same size there. A drop
in all worlds ends at rest on the ground, at 1.7 times real time or faster. Flights with PX4 in the newly loading worlds are still to do.

January 2 Claude: **R12 PyBullet keeps its motor law for walking robots.** That law gives standing legs less torque than their policies were
trained with. A corrected law was closer to MuJoCo offline, but passed 20 of 24 missions against 22, and the G1 lost two. The rules fixed
before the round therefore keep the old one. No robot fell ([results](evidence/r12-pybullet-pd-law-2027-01-02/README.md#results)).

January 2 Claude: **V13 GitHub's whole run passes.** Commit `15482b9d` passed the build of 25 packages, the fast (2752), physics (432) and
integration tests (1121) and the registry check
([run](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53252614350)). Another 382 tests were skipped there, because GitHub has
no meshes, no `/workspace` and not every engine.

January 2. [Mobile Fetch on MuJoCo](evidence/r36-local-arm-bench-2026-12-27/mobile-mujoco-20270102/README.md)
passed localization and both mapping screens. Navigation aborted at a
near-wall goal whose requested heading did not fit. The [matrix](evidence/support-matrix-2026-12-26/README.md)
now indexes 2,174 reports across 686 combinations. The latest rounds
passed 654, mixed 11, failed 20 and left one untested.
All five [assisted doorway combinations](evidence/r59-loaded-passage-2026-12-29/README.md#january-1-evidence-reconciliation)
passed once on their latest revisions. Across versions only 6/22 delivered.
The TIAGo laser experiment stalled at Nav2 startup. Gazebo F100 run 16
lost alignment before closure. PyBullet centipede lost support twice.
The four follow-ups are listed in the [handoff](../AGENT_HANDOFF.md).

January 2 Claude: **R12 the sixth B2 hill policy climbs but stamps, and is not adopted.** It meets five of six rules: it walks up
15° at 0.33 m/s when told 0.4 and never fell in 648 starts. Its feet land at up to 2.9 m/s, and the limit is 1.5. The cause is in the
trainer: the landing penalty measured the foot speed along the tilted shin instead of downwards. That is corrected and tested, and the
seventh run is queued ([results](evidence/r12-b2-balanced-gait-2027-01-02/README.md#results)).

January 2 Claude: **V13 GitHub runs the physics and integration tests again, and one still fails.** Commit `dff73b5c` passed the build of 25 packages, the fast
tests (2752), the physics tests (432) and the registry check. Of the integration tests 1120 passed and one failed
([run](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/53244308766)). The failing test reads the joints of the centipede wrongly;
the correction is in `6b762c38`. The focused gait tests passed locally. The earlier runs led to four repairs: the camera tests work with the older OpenCV
of Ubuntu 22.04, the cache of collision parts and the runtime folder no longer need `/workspace`, and a mesh that Git LFS has not
downloaded gives a clear message instead of using up the memory.

January 2 Claude: **R12 the G1 now stays at its goal while it turns to the goal heading.** On hills it used to drift 0.14–0.31 m
during that turn and miss. It now steps back while turning, and 22 of 24 missions pass on PyBullet, MuJoCo and Isaac instead of 17,
without a fall ([results](evidence/r12-g1-goal-hold-2027-01-01/README.md#results)).

January 2 Claude: **V13 every test file but one is now in a tier that GitHub runs.** 196 files had been in none. A test fails if a new
file is left out. The one still out needs the MuJoCo worlds regenerated, which is queued. A failing step no longer stops the later ones. The fast tests pass on GitHub again. One
physics test failed there and is corrected; the results of these files on GitHub are pending ([rules](../TESTING.md#tiers)).

January 2 Claude: **R12 MuJoCo and Isaac now publish exact clock stamps**, as PyBullet does since January 1. They had cut the last
nanosecond off about a third of them. Fifteen tasks were run once each with the change, from navigation on four robots to arm, shore
and underwater work, and all passed ([results](evidence/r12-other-clocks-2027-01-01/README.md)).

January 2 Claude: **V13 GitHub CI had been failing since December 28; the first cause is corrected.** Its fast tests run without ROS, and
twelve newer ones needed it, so the physics and integration tests after them never ran there. Those twelve now run in the integration
step. The thirteenth failure was a real gap: the Fetch and Ginger variants had no family in the robot filter; they do now. Eleven script
test files that no step ran are added. Whether the later steps pass is known once CI has run them.

January 2 Claude: **R12/V4 The Go2 and the A1 sidestep to their goals on hills.** Both used to pass some goals on one side and stop
0.25–0.33 m away. Now they keep their heading and walk straight to the end of the path, sideways if needed, when the way is free. 36 of 37 hill
missions pass, against 31 in the recorded runs before: Go2 25 of 25 (MuJoCo, Gazebo, Isaac), A1 11 of 12 (MuJoCo, Isaac), no fall
([results](evidence/r12-sidestep-2027-01-01/README.md#results)). The missed one is an A1 route that passed a block too closely;
wider route clearance is measured next. The B2's policy cannot sidestep, so it stays off there.

January 2 Claude: **R12/V4 The trained B2 and A1 hill policies are not adopted.** The fourth B2 policy lost its first three hill
missions, which the deployed one passed, so the round stopped ([results](evidence/r12-b2-gait-missions-2027-01-01/README.md)).
It cannot walk uphill. The training judge averaged over all headings and hid that; a new one,
[uphill.py](evidence/r12-uphill-2027-01-02/README.md), walks robots up, across and down. The policy could climb until about iteration 400 and then
traded speed for its gait reward. A sixth run with a third of that reward is
[queued](evidence/r12-b2-balanced-gait-2027-01-02/README.md) in place of the fifth. The third A1 policy passed 4 of 8 MuJoCo missions
and the deployed one 6 ([results](evidence/r12-a1-hill-missions-2027-01-01/README.md)). The deployed B2 policy follows 0.6 m/s much better
than its present 0.5; 48 missions comparing the two are [queued](evidence/r12-b2-walking-speed-2027-01-02/README.md).

January 1 Claude: **R12/V4 the G1 walks usefully on PyBullet at 1000 Hz physics: 6 of 12 missions pass, none of 12 at 500 Hz.**
It no longer creeps forward, does not fall and stops within 0.82 s. Five of six missions pass on flat ground and one of six on the
hills, where it drifts off the goal while it turns to the requested heading. The G1 stays on offer on PyBullet
([results](evidence/r12-pybullet-g1-rate-2027-01-01/README.md#results)).

January 1 Claude: **V13 the Go2 stops nearer to flat goals: 16 of 17 missions, 14 before.** It now walks on to its closest
approach instead of stopping on entering the 0.15 m tolerance. Gazebo goes from 8 to 10 of 11; MuJoCo and Isaac stay at 3 of
3. The median error at the second goal fell from 0.20 m to 0.10 m. One Gazebo goal beside a block still fails
([results](evidence/v13-go2-flat-goal-stop-2027-01-01/README.md#results)).

January 1 Claude: **R9.3 arms, mobile fetches and multi-leg terrain in the support matrix (254 earlier reports, no new runs).** They had been measured but could not be read by the indexer. They add 137 cells: 121 pass and 16 fail. Repeated arm moves pass in 89 of 92 cells; the three failures are the Robotiq 2F-140 on PyBullet. Mobile fetches pass in 17 of 25: Stretch 3 passes everywhere except through the doorway, and TIAGo passes on level ground only. Walking gaits cross the relief in 15 of 20; all five failures are the centipede. The matrix now has 682 cells, of which 643 pass ([matrix](evidence/support-matrix-2026-12-26/README.md#arms-mobile-fetches-and-walking-gaits)).

January 1 Claude: **R12/V4, the walking policies on PyBullet measured with correct clock stamps.** 14 of 24 missions pass: Go2 5 of
6, A1 5 of 6, B2 4 of 6, G1 none. The policy no longer misses ticks, which the first round (15 of 24) still did; the passes hardly
changed. The Go2W passes its walking screen three times out of three. The G1 creeps forward at the 500 Hz physics rate; a queued round
at 1000 Hz decides whether it stays on offer on PyBullet
([results](evidence/r12-pybullet-clock-2027-01-01/README.md#results)).

January 1 Claude: **R12, a training reward against stamping feet, and the A1's third hill policy gets a second chance.** The
B2's fourth hill policy walks at every speed but stamps. The trainer's new `--soft-landing` charges for the speed a foot has just
before it lands; the fifth B2 run with it is queued ([rules](evidence/r12-b2-soft-landing-2027-01-01/README.md)). The older policies were judged
again on the corrected hills. The A1's third one follows every command on 15°, also backward and sideways, where the deployed policy
does not, so it will drive paired missions again. The B2's second and third and the A1's second stay unused
([results](evidence/r12-heightfield-feet-2027-01-01/README.md#rule-3-trained-policies-on-the-corrected-ground)).

January 1 Claude: **R12/V13, MuJoCo's hills no longer push feet sideways, and the B2's new policy may drive missions.** Where a
foot presses 2 cm or more into a MuJoCo heightfield, the engine pushed it sideways instead of up, and a robot with heavy steps got
stuck. One engine flag cures it, in the trainer and in the launch for the A1, B2, Go2 and G1. The deployed policies step lightly and
hardly change on a uniform slope; 23 of their 26 hill missions pass on the corrected ground, 24 before, none with a fall
([results](evidence/r12-heightfield-feet-2027-01-01/README.md#results)). The B2's fourth hill policy was the one that got stuck. On
corrected ground it meets the four rules fixed before its training: it walks at 0.2 m/s where the deployed policy stands still and
does not fall in 648 starts up to 25°. Its 16 missions against the deployed policy are queued. It lands hard, which the next run has to cure
([results](evidence/r12-b2-gait-reward-2027-01-01/README.md#results)).

January 1 Claude: **V4, a mission ends when the robot stays on the ground.** Nav2 keeps driving a robot that lies on its side until the goal times out. [sim_nav_mission.py](../../scripts/sim_nav_mission.py) now ends the goal with `outcome: fell` once the body has been tipped past 60° for 45 s of simulated time and does not send the next goal. The limit leaves room for the G1's get-up, which took up to 22 s. Replaying 243 recorded missions of walking robots, it would have cut short none that passed and stopped three that had failed 27 to 54 s earlier.

January 1 Claude: **R12/V4 walking policies run on PyBullet too, 15 of 24 missions pass.** Until now the launch rejected
them there. The Go2, A1 and B2 pass 14 of 18, the G1 1 of 6 with one fall on the hills. The round ran with a clock fault that made the policy miss
a fifth of its ticks, so it is repeated before anything goes into the support matrix
([results](evidence/r12-pybullet-walking-2027-01-01/README.md#results)).

January 1 Claude: **R12/V13 hills on Isaac have their declared friction again: 16 of 18 missions pass, 12 before.** The
terrain had been built without it, so walking robots stood still on 19–20° slopes. The A1 passes 5 of 6 instead of 2 and
the G1 6 of 6 instead of 4. The B2 missed one goal by 0.02 m and then passed 3 of 3 repeats. What is left is one sideways miss of the A1,
which the optional sidestep (off by default) is meant for ([results](evidence/r12-isaac-terrain-friction-2027-01-01/README.md#results)).

January 1 Claude: **R12/V13 the Go2, A1 and B2 now walk on to their closest approach at a goal: 34 of 41 hill missions,
31 before.** No drive is broken off beside the goal any more. The Go2 on Gazebo passed 8 of 11 instead of 9, but its
three lost goals then passed 9 of 9 repeats with either checker, so there the change shows neither gain nor loss
([results](evidence/r12-goal-arrival-2027-01-01/README.md#results)).

January 1 Claude: **R12 the G1 gets up on MuJoCo with the contacts that hold its feet, and now has them.** Its get-up
had failed with them because the get-up policy's joint gains took effect up to 20 ms late. MuJoCo now applies them at
every physics step. The G1 got up and walked on in all 25 falls, 13 of them with these contacts. The Go2 got up in all
9 falls; two of them miss the walking check because the push left it beside a wall, so its rule was not met as
written ([results](evidence/r12-g1-get-up-contacts-2027-01-01/README.md#results)).

January 1 Claude: **V13 the Go2 turns towards its route first: 11 of 14 flat missions, 9 before.** Gazebo goes from 3
to 5 of 8; MuJoCo and Isaac stay at 3 of 3. No drive is aborted any more. The three missions that still fail on Gazebo
end 0.28 to 0.30 m from the second goal, just over the 0.25 m limit
([results](evidence/v13-go2-turn-first-2027-01-01/README.md#results)).

January 1 Claude: **R12 dogs at hill goals: 35 of 41 missions with the new goal checker, 31 before, not adopted yet.**
The Go2 gains three and passes all 23 on Gazebo and MuJoCo, and the A1 on Isaac goes from 0 to 2 of 3. But two drives on
MuJoCo (A1, B2) were aborted 0.10 and 0.05 m from the goal, because the robot walked on beside an obstacle where replanning
fails. The A1 then passes 5 of 7 there instead of 6, which the rules do not allow. Such a drive now counts as arrived;
the corrected version repeats the 41 missions ([results](evidence/r12-goal-arrival-2027-01-01/README.md#first-round)).
The foot contacts for the A1, B2 and Go2 are installed, and the G1 still gets up 3 of 3 times.

January 1 Claude: **R12 stiffer foot contacts on MuJoCo for the A1, B2 and Go2, not for the G1.** In three repeats
with each setting the B2's flat mission came out equal. The G1 got up from its front 3 of 3 times with the old
contacts and 0 of 3 with the new, so it keeps the old ones. With this choice 20 of 26 hill missions pass, 15
before. The setting is now per robot, because the first patch would also have changed robots that were not
measured; its installation is queued ([results](evidence/r12-mujoco-foot-creep-2026-12-31/README.md#repeats)).

January 1 Claude: **V13 why the Go2 stops just after the start on the flat obstacle map.** It walks an arc into the
block beside it instead of turning towards the route first. The setting dates from an older walking policy that
could not turn on the spot. When it turns first, all 18 recorded first drives and 56 random ones reach the goal in an
offline replay, against 10 and 42 now. The simulator round is queued
([analysis](evidence/v13-go2-turn-first-2027-01-01/README.md)).

January 1 Claude: **V13 Go2 on the flat obstacle map on Gazebo: 3 of 6 missions, 2 of 6 before.** The finer localization settings for this map stay, and MuJoCo stays at 3 of 3. No goal was aborted with them, but one mission in six is a small gain. Two of the three failures start with a "collision ahead" stop within about a second of the start; it happened as often without the settings, and its cause is open. One goal was missed by 2 cm (0.271 m, limit 0.25 m) ([results](evidence/v13-go2-gazebo-flat-2026-12-31/README.md#results)).

January 1 Claude: **R5.7 more solver iterations do not repair the 2F-140 on PyBullet.** The pads lean less, but the
parts still tilt in the hand: box and arch together placed 10 of 20 instead of 15. The setting was taken out again
and the other eight runs were not started, because its rule could no longer be met. This gripper stays experimental
on PyBullet ([results](evidence/r57-pybullet-torsion-2026-12-31/README.md#results-1)).

January 1 Claude: **R12 the A1's aborted hill mission was a fall.** It tipped over while turning across a slope of
about 20°, the only fall in the 60 missions of the foot-contact round. The cause is not known. Navigation kept
commanding the fallen robot for about 100 s
([results](evidence/r12-mujoco-foot-creep-2026-12-31/README.md#results-of-the-round)).

January 1 Claude: **V13 Husky passes 6 of 6 missions on Gazebo.** With a sideways wheel slip of 0.001 it turns about its own centre, and its goal errors are at most 0.126 m. Without the slip it failed all 12 missions. Husky now passes `nav_obstacle` on all four simulators; the support matrix has 512 of 537 cells passing ([results](evidence/v13-failing-cells-2026-12-26/README.md#husky-on-gazebo-turns-about-the-wrong-point)).

January 1 Claude: **R12/V13 why three dogs still stop too far from their hill goal is known, and a fix is queued.** The
planner may end a path 0.10 m from a goal with little room, and the goal checker stops the robot 0.15 m before that
end, so together they use up the whole 0.25 m. The fix lets the Go2, A1 and B2 walk on inside the tolerance to their
closest approach. 41 missions on MuJoCo, Gazebo and Isaac, each before and after, will decide whether it stays
([cause and rules](evidence/r12-goal-arrival-2027-01-01/README.md)).

January 1 Claude: **R12/V13 stiffer foot contacts on MuJoCo pass 21 of 26 hill missions instead of 15.** No robot
passes fewer. Two other checks were lost: the B2's flat mission (0.296 m from its goal) and the G1's get-up from its
front. Both are queued three times with each setting; a robot that does worse keeps the old contacts
([results](evidence/r12-mujoco-foot-creep-2026-12-31/README.md#results-of-the-round)).

January 1 Claude: **R5.7 both Robotiq hands keep the softer grip on MuJoCo.** The three cases that decided the 2F-140's setting all placed 10 of 10, at most 1.1 mm and 1.1° off: the cube with two seeds and the arch with a second seed. The arch still slides up to 9 mm in the 2F-140's hand during a move; the cause is not known ([results](evidence/r57-robotiq-mujoco-grip-2026-12-31/README.md#results-january-1-2027)).

January 1 Claude: **R5.7 the YuMi's camera task on Isaac is solved.** The overhead camera now reads the turn of the small cube from all its pixels instead of a few corners. All six repeat tasks placed 20 of 20 cubes, at most 1.9 mm and 1.6° off. 19 of the 20 camera rounds now pass; the 2F-140 on PyBullet is left, and its repeat is queued. On Isaac the camera still misjudged two turns by about 5°, which the closing gripper corrected ([results](evidence/r57-camera-heading-2026-12-31/README.md)).

December 31 Claude: **R5.7 why the 2F-140's pads lean on PyBullet is known, and a fix is queued.** The engine's default of 50 solver iterations is too few to keep the coupled finger joints together under a part. With 1000 iterations the hand alone leans about 0.8° instead of 2° and grips the 100 mm box along its whole height. Ten arm runs, five tasks with two seeds each, will decide whether the setting stays ([cause and rules](evidence/r57-pybullet-torsion-2026-12-31/README.md)).

December 31 Claude: **R3.6 EVE R3 now passes all its checks on Isaac.** With physics at 240 instead of 60 Hz, all 19 joints pass the arm screen, it drives at 0.161 of 0.16 m/s, and it passes 3 of 3 missions with goal errors up to 0.096 m (limit 0.25 m). On December 27 it had failed all three checks. The cost is speed: Isaac runs at about 0.19 times real time in the drive check, before 0.61. Two cells of the support matrix change from failed to passed ([results](evidence/r36-eve-2026-12-26/README.md#isaac-at-240-hz-december-31-all-checks-passed)).

December 31 Claude: **V13 the first Husky mission round on Gazebo did not test the wheel slip.** The launch file left the slip out of navigation launches, so the six missions repeat the old behaviour (0 of 6, still about 0.2 m sideways per radian). The launch file is corrected in a patch with a test of the spawned model, and the round is queued again with the same seeds and rule ([results](evidence/v13-failing-cells-2026-12-26/README.md#husky-on-gazebo-turns-about-the-wrong-point)).

December 31 Claude: **R12 the third A1 hill policy is not adopted: 2 of 11 missions, the deployed policy 5 of the same 11.** It no longer crouches and turns well, but it walks 41 % faster than commanded and gave up on 7 of 18 hill goals (deployed 4). The deployed policy also did worse than on December 27 at the same goals, 3 instead of 4 of 9 hill missions, so the A1 on the 25° map in MuJoCo now counts as failed in the support matrix. Sliding feet contribute to this on MuJoCo. A comparison with better foot contacts is queued, and further A1 and B2 training waits for it ([results](evidence/r12-slope-training-2026-12-26/README.md#a1-r3-on-the-hill-missions-december-31)).

December 31 Claude: **R5.7 softer Robotiq grip on MuJoCo: 8 of 9 cases passed.** The 2F-85 passed all four and its parts shift at most 1.3 mm in the hand instead of 14.5 mm. The 2F-140 placed the arch 10/10 (before 8/10) but the cube 9/10: the node refused one move before the arm moved, because planning had kept it from reading the arm's state. That is corrected for every fixed arm, and three cases that decide the 2F-140's setting are queued ([results](evidence/r57-robotiq-mujoco-grip-2026-12-31/README.md)).

December 31 Claude: **R5.7 the YuMi on Isaac now places off-centre parts and arches, but still misses one camera move.** With box-shaped finger pads both parts went from 8 to 10 of 10 moves, and the cube stayed at 10 of 10 ([results](evidence/r57-yumi-isaac-2026-12-31/README.md)). The camera task placed 19 of 20 again. The grip was not the cause: the overhead camera reported a cube turned by 9.2° as straight. This estimate is up to 4° off on MuJoCo and up to 13° on Isaac. A better one is prepared and cuts the mean error on drawn images from 1.0° to 0.3°; six camera tasks are queued to test it ([cause and rules](evidence/r57-camera-heading-2026-12-31/README.md)).

December 31 Claude: **R5.7 the 2F-140 on PyBullet now holds off-centre parts, but passes only 2 of 5 tasks.** Friction against twisting raised the off-centre part from 5 to 10 of 10 moves. The arch stays at 9 of 10, the camera task reached 19 of 20, and the box fell from 9 to 6 of 10. The coupled finger joints give way under load on PyBullet, so the pads lean outward by up to 4.3° and hold the box only along its top edge. The other three simulators do not show this. A probe of stiffer couplings is queued ([results](evidence/r57-pybullet-torsion-2026-12-31/README.md)).

December 31 Claude: **R5.7 the Panda now passes its camera tasks on all four simulators, and the 2F-140 holds parts on Gazebo.** All 12 repeat cases passed: 220 moves, at most 2.2 mm and 3.9° off. Before, the Panda stopped early in seven of its eight rounds and the 2F-140 placed no box at all on Gazebo. Of the 20 camera rounds 18 now pass; the 2F-140 on PyBullet and the YuMi on Isaac are being repeated. Each case is one random seed ([results](evidence/r57-arm-repairs-2026-12-31/README.md)).

December 31 Claude: **R10.6 the hexapod and octopod now pass every relief case on all four simulators; the centipede passes 3 of 8.** The repeat asked only for turn rates that each robot's stride allows and passed 8 of 13 cases. By the newest run of each case, 19 of 24 pass. On 40 mm relief the centipede's right turn covers 0.43 to 0.50 of the command (limit 0.5) on MuJoCo, Gazebo and Isaac. On PyBullet too few of its feet carry load when it starts to walk, so it stops ([report](evidence/r106-gait-terrain-2026-12-26/README.md#second-round-december-31)).

December 31 Claude: **V13 the B2 passes `nav_obstacle` on Isaac, 6/6.** Before, two of six missions were aborted about 0.5 m short of a goal near a wall, because the planner treated the 1.1 m long robot as a circle. It now plans forward curves with the robot's real outline, as on MuJoCo. The largest goal error was 0.234 m, against a limit of 0.25 m. The support matrix now has 509 of 537 cells passing ([report](evidence/v13-failing-cells-2026-12-26/README.md)).

December 31 Claude: **V13/R3.6 the PR2 casters are confirmed; Husky on Gazebo and EVE on Isaac have a measured fix.** The PR2 passed 3/3 missions on MuJoCo too, so it passes on all three simulators ([report](evidence/r36-pr2-casters-2026-12-27/README.md)). On Gazebo a sideways wheel slip of 0.001 makes Husky turn about its centre at 0.15 rad/s, instead of drifting 0.25 m per radian; its speed ahead and in reverse stays the same ([report](evidence/v13-failing-cells-2026-12-26/README.md#husky-on-gazebo-turns-about-the-wrong-point)). On Isaac EVE stands still with physics at 240 instead of 60 Hz ([report](evidence/r36-eve-2026-12-26/README.md#solver-comparison)). Missions for both robots are queued, so neither counts as repaired yet.

December 31 Claude: **R9.1 every imported model is now traced to its source.** The ten open factory models and the other ARIAC models come from OSRF's ARIAC 2018 software (Apache-2.0). The hospital's `HOSPI` robot is Open-RMF's `HospitalRobot` (Apache-2.0). Two Kinova meshes rest on the BSD-2-Clause licence of example-robot-data. The owner decisions stay open: Fetch is non-commercial, the experiment rooms and dynamic world have no licence, NASA's originals are offline, and Ginger and the PR2 have a BSD tag but no licence file ([report](evidence/r91-model-licences-2026-12-26/README.md)).

December 31 Claude: **R5.7 the Robotiq hands grip more softly on MuJoCo; the repeats are queued.** The finger motors were asked for more torque than they have, so the grip shook and light parts crept up the 2F-85's pads. With a lower stiffness the largest creep in a hand-only check fell from 1.8 to 0.5 mm. That check does not reproduce the 2F-140's two arch failures, so its setting stays only if the arch round improves on 8/10 ([cause, check and rules](evidence/r57-robotiq-mujoco-grip-2026-12-31/README.md)).

December 31 Claude: **R5.7 two more grip repairs are in code; their repeats are queued.** On PyBullet parts twisted in the Robotiq 2F-140, because that engine has no friction against twisting by default. With the new setting the worst turn in a hand-only check fell from 90 to 4.6 degrees ([check and round](evidence/r57-pybullet-torsion-2026-12-31/README.md)). On Isaac parts slid about 10 mm down the YuMi's fingers in every lift of the offset part and the arch. Its finger pads now collide as boxes, which has not run in a simulator yet ([cause and round](evidence/r57-yumi-isaac-2026-12-31/README.md)).

December 31 Claude: **R5.7 the causes of the failed Panda and 2F-140 rounds are found and corrected in code.** The Panda pushed a placed cube on its straight way Home, and its planner did not try a second grasp when the first one could not be placed. On Gazebo parts swung in the 2F-140 because the physics engine has no friction against twisting. The arm panel has a new option **Return Home afterwards**. The repeat has passed since, see the entry above ([causes, changes and limits](evidence/r57-arm-repairs-2026-12-31/README.md)).

## December 31 review

- [Lab servos](evidence/r36-lab-servos-2026-12-26/README.md) for the fixed PR2, three
  R2 upper bodies and the R2 foot gripper: all 15 joint screens now pass.
- [Driven PR2](evidence/r36-pr2-casters-2026-12-27/README.md): with the casters corrected it
  passed 3/3 missions on Isaac, PyBullet and MuJoCo. The fix is confirmed.
- [B2 on nav_obstacle](evidence/v13-failing-cells-2026-12-26/README.md): with the robot's real
  outline in the planner it passed 6/6 missions on Isaac (4/6 before). MuJoCo stays at 4/6.
- [Support matrix](evidence/support-matrix-2026-12-26/README.md): 552 reports added, 2,124
  records in 682 cells. Bumperbot now passes `simple_office` on all four simulators, 13/13. TIAGo now passes `nav_obstacle` on Isaac, 3/3.
- [EVE on Isaac](evidence/r36-eve-2026-12-26/README.md): with physics at 240 Hz it passes the
  arm screen, the drive check and 3/3 missions. It runs at about a fifth of real time there.
- [Multi-leg walking on open relief](evidence/r106-gait-terrain-2026-12-26/README.md): 19 of 24
  cases pass by their newest run. The hexapod and octopod pass all theirs. The centipede passes 3 of 8:
  it turns right too slowly on some patches of 40 mm relief and cannot start walking on PyBullet.

- [Centipede seating](evidence/repeats-2026-12-29/README.md#centipede-foot-adjustment) now requests smaller unloaded foot adjustments. Both Gazebo [terrain repeats](evidence/repeats-2026-12-29/precision-dec31.json) passed acquisition and one goal. PyBullet stopped twice on inadequate support.

- [Go2 r1](evidence/r12-slope-training-2026-12-26/README.md#december-31-go2-decision)
  improved stopping on both simulators but lost 11 hill successes. Keep the deployed policy.
- [Walking robots on MuJoCo hills](evidence/r12-mujoco-foot-creep-2026-12-31/README.md): their feet
  creep downhill, up to 58 mm/s for the Go2 above 20°, while odometry sees nothing. On a tilted plane stiffer
  contacts cut the standing creep of the A1, B2 and G1 from 13–48 to 1–4 mm/s. The A1, B2 and
  Go2 get them, the G1 does not (January 1 entry above). The trainer offers the same contacts
  as `--sticking-contacts`; no policy has been trained with them yet.
- [Go2 on the flat obstacle map on Gazebo](evidence/v13-go2-gazebo-flat-2026-12-31/README.md): a 0.23 m
  localization error put the scanned obstacle on the goal, so no path was found. Replayed with the B2's
  localization settings for this room, the mean end error falls from 0.154 to 0.040 m. The before/after round is finished (January 1 entry above).
- [Rear-steer car in the warehouse](evidence/v13-rear-steer-warehouse-2026-12-31/README.md): no tested
  planner or controller setting passes the narrow gap from more than half of the new starts. The cell stays failed.
- [Oomwoo](evidence/repeats-2026-12-29/README.md#december-31-vacuum-timeout)
  moved but timed out at 0.085× real time. All three [5 ms wall pushes](evidence/repeats-2026-12-29/step5-dec31.json) passed at median 0.426×. [The first room run](evidence/repeats-2026-12-29/rooms-dec31.json) cleaned 94.0% and finished charging. Run 2 stopped at 90.2% and run 3 charged at 92.6%. With bounded recovery, [all three repeats](evidence/repeats-2026-12-29/rooms-stall-local-dec31.json) charged at 92.5–95% coverage on the same room pair. All 14 cleaning-tab tests passed, including demo setup. The measurements were headless.
- [TIAGo](evidence/r59-loaded-passage-2026-12-29/README.md#december-31-tiago-doorway)
  delivered and withdrew on MuJoCo with the finer grid. A second crossing passed but placement planning stopped. Two subsequent attempts aborted during carry, including the room-specific AMCL trial. The [next repeat](evidence/r59-loaded-passage-2026-12-29/costmap-tiago-mujoco.json) delivered and withdrew without warnings. The first candidate succeeded without an alternate elbow seed. The GUI lists five simulator-assisted doorway deliveries across TIAGo and Stretch 3.
- [Gazebo F100](evidence/r143-pro630-f100-2026-11-20/README.md#december-31-gazebo-carry-timing)
  lost contact after lifting. Display now ramps loaded drive commands in simulation time. Run 11 stopped before closing. Runs 12 and 13 lost contact during lift. Bounded grip adjustment alone did not resolve it. At 2000 Hz, run 14 timed out before closure on stale alignment samples. [Run 15](evidence/r143-pro630-f100-2026-11-20/gazebo-display-can15-2026-12-31.json) aligned and timed out during closure.

## December 30 follow-up

- [Fixed-base Fetch on Isaac](evidence/r36-local-arm-bench-2026-12-27/README.md#december-30-fetch)
  passed all 12 channels, Stop, command loss and the GUI exercise.
- [Mobile Fetch](evidence/r36-local-arm-bench-2026-12-27/README.md#mobile-registration-on-december-30)
  passed driving, command loss and arm checks on MuJoCo, Isaac and PyBullet in
  Display on `nav_empty`. All three are registered locally.
- [Doorway deliveries](evidence/r59-loaded-passage-2026-12-29/README.md#december-30-earlier-alignment)
  passed for Stretch 3 and TIAGo on PyBullet and Isaac. MuJoCo TIAGo
  crossed and docked but stopped at placement planning. A retry aborted during carry.
- [Contact repeats](evidence/repeats-2026-12-29/README.md#december-30-contact-audit)
  passed 3/7 paired gait missions. The previous wall-push trials used
  unreinforced geometry because SLAM skipped staging. The launcher
  now forwards the prepared world to active Gazebo modes.
- The [F100 can](evidence/r143-pro630-f100-2026-11-20/README.md#december-29-short-can-repeats)
  slipped again on Gazebo. [PyBullet](evidence/r143-pro630-f100-2026-11-20/pybullet-localization-2026-12-30.json)
  lost two lifecycle service replies before AMCL started. The startup probe now covers
  both lifecycle managers. [Can 9](evidence/r143-pro630-f100-2026-11-20/pybullet-nav-can9-2026-12-30.json) completed delivery and withdrawal.
- [Staged wall pushes](evidence/repeats-2026-12-29/README.md#december-30-staged-world-and-gait-trim)
  passed 3/3. All three cleaning runs failed controller activation. The [longer timeout](evidence/repeats-2026-12-29/activation4-startup.json)
  restored motion (1.06 m). Recording resumed after a gap. Coverage remains open.
  Centipede passed one of four pairs.
- Camera-guided arms passed [14/20](evidence/r57-camera-arms-2026-12-26/README.md),
  two-table [8/12](evidence/r57-place-camera-2026-12-26/README.md), compound parts
  [27/32](evidence/r57-compound-arms-2026-12-26/README.md) and 2F-140 repeats
  [1/4](evidence/r57-robotiq140-pick-place-2026-12-26/README.md).
- [Valkyrie r4](evidence/r12-valkyrie-walk-2026-12-26/README.md) failed tracking.
  [ANYmal r3](evidence/r12-anymal-r3-2026-12-27/README.md) lost forward speed.
  [Slope comparisons](evidence/r12-slope-training-2026-12-26/README.md) retain deployed policies.

## December 29 navigation and contact

- [Hill trials](evidence/repeats-2026-12-29/hill-table.md) passed 15/30
  with footprint clearing and 8/30 without. The generated terrain
  launch default now enables it. Fifteen routes still failed.
- [Multi-leg trials and vacuum contact](evidence/repeats-2026-12-29/README.md)
  show 18/23 paired gait missions and a failed wall push. The new
  disarmed foot adjustment and floor-level wall collisions need repeats.

## December 29 measured controls and delivery

- [F100 short can](evidence/r143-pro630-f100-2026-11-20/README.md#short-can-with-encoder-monitoring-on-december-28-and-29)
  passed MuJoCo Navigation with both costmaps and continuous encoder
  monitoring. PyBullet stopped on excess motion, then a short lift.
  Gazebo closed both pads but lost contact lifting the can. Earlier Display deliveries on MuJoCo, PyBullet
  and Isaac remain recorded.
- [Fixed-base controls](evidence/r36-local-arm-bench-2026-12-27/README.md#december-29-controls-and-gui)
  passed through the GUI on all three Ginger backends and on PyBullet
  and MuJoCo Fetch. Isaac Fetch subsequently passed the [December 30 GUI run](evidence/r36-local-arm-bench-2026-12-27/isaac-gui-2026-12-30.json).
- [Loaded room crossing](evidence/r59-loaded-passage-2026-12-29/README.md)
  remains open. TIAGo stopped in the doorway and Stretch 3 stopped turning
  after pickup. The new route uses the loaded hull to align the crossing
  and sends a straight FollowPath segment after entry. The verifier
  now requires both actions and two costmap confirmations at each end.
- [MuJoCo engine](evidence/p4-static-flex-2026-12-26/README.md#december-28-contact-comparison-with-implicitfast)
  matched the baseline in four implicitfast wheel comparisons. The
  [four moving missions](evidence/p4-static-flex-2026-12-26/README.md#december-29-moving-missions-above-real-time)
  passed at 1.049–1.050× on the registered experimental engine.
- [Other repeats](evidence/repeats-2026-12-29/README.md) include 13/13 office
  passes, 15/30 hill passes with clearing and 18/23 paired gait missions.
  The Gazebo vacuum remained stuck on the furnished CELISCA map.

## Earlier checkpoints


December 27 Claude: **R12 The second A1 hill policy is not adopted: 3 of 11 missions, the deployed policy 6 of the same 11.** In the trainer it turned much better. In the simulators it crouches at about two thirds of its standing height and stops 0.34 to 0.47 m short on the flat map, where the deployed policy passes. On the hills alone the two are close (3 and 4 of 9). The next A1 run has a reward for body height and is training ([missions](evidence/r12-slope-training-2026-12-26/README.md#a1-r2-on-the-hill-missions)). **R9.3** The support matrix now has 537 cells: 505 passed, 13 mixed, 18 failed and 1 not tested. New are EVE's first round, passed on MuJoCo and PyBullet and failed on Isaac, and these A1 missions. A drive check now also fails if the robot moves more than 1.5 times faster than commanded ([matrix](evidence/support-matrix-2026-12-26/README.md)).

December 27 Claude: **R5.9 Stretch 3 and TIAGo now follow Nav2's path with Regulated Pure Pursuit instead of DWB; not driven yet.** DWB can stop in front of a door, and a recalculation of its scoring shows that no inflation setting cures this from every start. With pure pursuit the calculated drive through the door arrives in 6 of 6 cases for both robots, with 0.10 m of room. A round of 30 runs is queued: 15 fetches through the doorway, and 15 ordinary navigation missions to check that nothing got worse ([criteria](evidence/r59-rooms-rpp-2026-12-27/README.md)).

December 27 Claude: **R3.6 the PR2 now drives at 99 % of the commanded speed on Isaac; TIAGo is still slow.** The base no longer stops when a held arm sways. The PR2 reached 0.237 of 0.24 m/s (56 % before) and passed 2 of 3 missions. Its casters still blocked the base for seconds at a time, because the steering limit lay at straight ahead and the controller ignored the real caster angles. Both are changed in code, and a round on all three simulators is queued. TIAGo stays at 52 % and 0 of 3 missions, so the arm was not its cause; a wheel probe is queued ([round](evidence/r36-isaac-drive-hold-2026-12-26/README.md), [casters](evidence/r36-pr2-casters-2026-12-27/README.md)).

December 27 Claude: **V13 The vacuum fails in the CELISCA lab because it slips into a wall.** The second round is 0 of 3: 59 % cleaned twice, then stuck, and one timeout. Gazebo lets the robot touch a mesh wall only from the side its triangles face, and in this lab about 70 % of the reachable wall faces point the wrong way. In one run the robot passed right through a wall. On Gazebo the walls of all CELISCA maps now hold from both sides; unit tests pass and a third round with a push test is queued. The matrix cell stays failed ([cause and criteria](evidence/v13-failing-cells-2026-12-26/README.md#on-gazebo-the-celisca-walls-held-from-one-side-only)).

December 27 Claude: **R5.7 the Robotiq 2F-140 on the FER passes on MuJoCo and Isaac, not yet on PyBullet and Gazebo.** It moved a 4 cm cube and a 100 mm box ten times each: 10 of 10 on MuJoCo and Isaac (at most 2.2 mm off), 9 of 10 on PyBullet and 0 of 10 on Gazebo. On Gazebo the fingers used the source's 1000 N·m limit and pressed into the part. On PyBullet the box slipped once, and once the arm rested a hair past a joint limit. All three are corrected in code, and the four failed rounds are queued again. [Results](evidence/r57-robotiq140-pick-place-2026-12-26/README.md).

December 27 Claude: **R3.6 the R2 upper bodies, the R2 foot gripper and the fixed PR2 on lab servos: 4 of 15 screens passed.** PyBullet passed four of five. On MuJoCo the R2's neck and chest meshes meet inside the declared joint range, and the PR2's torso lies inside the collision shape of its own fixed base. Isaac could not find the R2's joints because their names contain slashes, and one PR2 forearm crept 0.0101 rad/s after a stop (limit 0.01). The gripper only failed a check that its range was too short for. All five causes are corrected in code with the limits unchanged, and the 11 failed screens are queued again. [Results](evidence/r36-lab-servos-2026-12-26/README.md).

December 27 Claude: **R5.9 Stretch 3 carried the block through a doorway in 4 of 6 rounds; TIAGo in none of 9.** Both causes are known. Stretch 3 stopped in front of the door once on PyBullet and once on Isaac, because its local planner ignores walls when it measures the distance to the goal. TIAGo refused the carry each time, because the second room was too small for it to turn with the block. The room is now larger. Stretch 3 still needs another controller, and no round has run on the new map ([results](evidence/r59-rooms-fetch-2026-12-26/README.md)).

December 27 Claude: **R3.6 Cassie and the ToddlerBot 2XM walk in MuJoCo Display: 3 of 3 rounds each, without a fall.** Flat floor only. Cassie uses Oregon State's published policy and follows forward commands up to 1 m/s within 5 %; it drifts to the left while stepping in place. The 2XM uses the policy of the 2XC and tracks like it: it curves to the right and hardly moves sideways ([Cassie](evidence/r36-cassie-2026-12-26/README.md), [2XM](evidence/r36-toddlerbot-2xm-2026-12-26/README.md)).

December 27 Claude: **V13 The open office fails because its map lacked parts the lidar sees; the map is corrected and a third round is queued.** With this room's new localization settings Bumperbot passed 5 of 6 on Gazebo, 3 of 3 on MuJoCo and 1 of 1 on PyBullet, and failed its one Isaac run. The table has panels inside its outline that the map generator had left unknown. In a replay of nine recorded runs, the final position error passed 0.25 m in 12 of 54 repetitions with the old map and in none with the panels drawn. That is a replay; the third round has to confirm it. The matrix totals do not change ([results](evidence/v13-failing-cells-2026-12-26/README.md#the-office-map-lacked-the-tables-inner-panels)).

December 27 Claude: **R3.6 the PR2 passed its repeat: it navigates on MuJoCo, PyBullet and Isaac, and all 20 lab joints follow.** With its navigation settings installed it passed 3 of 3 missions on MuJoCo and 3 of 3 on PyBullet, with true errors of at most 0.16 m; Isaac had already passed 3 of 3. The wrist rolls that stood still on MuJoCo now turn at the commanded speed. Still open is the base speed on Isaac, about half of what is commanded; the fix has its own queued round ([results](evidence/r36-pr2-drive-2026-12-26/README.md#repeat-december-27)).

December 27 Claude: **R12 The G1's queued hill training now uses Unitree's own walking rewards.** Its first
training used the rewards for four-legged robots and never followed a command. The waiting GPU run would have
used the same ones, so it was replaced before it started. The conditions for going on to the hill missions are
fixed in the [evidence README](evidence/r12-slope-training-2026-12-26/README.md#g1-r1). The training has not run yet.

December 27 Claude: **R12 Valkyrie learned to stand still on command, but does not walk well enough yet.** After
its second training it no longer runs away as after the first. It reaches 0.19 m/s when told to walk at 0.6 m/s,
drifts sideways when it should turn right, does not step to the right, and fell once in nine commands while walking
backward. A new training from scratch on the GPU is queued. It learns left and right alike from the start and gets
a reward for body height. Its limits were set beforehand
([measurements](evidence/r12-valkyrie-walk-2026-12-26/README.md)).

December 27 Claude: **R12 The third B2 hill policy no longer crouches (experimental, not adopted).** It was the
first run with a reward for body height, and it walks at 0.89 to 0.94 of its standing height. It is closer to the
commands navigation sends than the deployed policy. It walks a third too fast, ignores slow turns, backward and
sideways commands, and fell in 5 of 216 starts on 25° hills. Its hill missions are queued. The run also showed that
learning from left/right mirrored samples does nothing for a policy that is already lopsided. The trainer now leaves
those samples out ([measurements](evidence/r12-slope-training-2026-12-26/README.md#b2-r3)).

December 27 Claude: **R3.6 NASA's Valkyrie moves all 58 joints on MuJoCo too.** The repeated screen passed, so
the complete robot now passes on MuJoCo, PyBullet and Isaac while it hangs by the pelvis. It still cannot stand
or walk ([results](evidence/r36-valkyrie-2026-12-26/README.md)).

December 27 Claude: **R10.6 PyBullet is no longer slow on relief.** The six- and eight-legged robots and the
centipede ran at 0.06 times real time there and failed all five relief goals. The cause was that the floor, the
relief and the walls collided with each other in every physics step. They no longer do, and a step takes 0.3 to
1.0 ms instead of 15 to 16 ms. The five goals are queued again
([measurements](evidence/r106-gait-terrain-nav-2026-12-26/README.md)).

December 27 Claude: **R12 Every four-legged walking policy trained here crouches.** The B2, A1, Go2 and ANYmal
policies walk at 0.61 to 0.75 of their standing height, while the deployed A1, B2 and Go2 policies walk at 0.87
or more. The ANYmal has no other walking policy. The trainer now rewards body height for these four robots. The
B2 run in progress uses it, and so will the queued A1, Go2 and ANYmal runs
([measurements](evidence/r12-slope-training-2026-12-26/README.md#other-trained-policies-crouch-too)).

December 27 Claude: **V4 Most aborted hill goals have a known cause; a fix is ready to test.** In six of eight
recent cases the robot already stood on a blocked cell of the map, so the controller and every recovery move
refused to start. A new option frees the cells under the robot. It is off by default until 60 queued missions
compare both settings ([rules](evidence/v4-footprint-clearing-2026-12-27/README.md)). The matrix now also counts
the B2's eight newest runs. On hills 0 of 3 pass in MuJoCo and 2 of 3 in Isaac; on the flat obstacle map 0 of 1 in
each. Two of the MuJoCo hill runs stopped 0.27 and 0.30 m from the goal, outside the matrix's 0.25 m limit.

December 27 Claude: **R12 The second trained B2 hill policy crouches and is not adopted.** It passed 0 of 6
hill missions in MuJoCo and Isaac; the deployed policy passed 4 of 6 at the same goals. The walking task gave
no reward for body height. The B2's now does, and the queued third run uses it
([results](evidence/r12-slope-training-2026-12-26/README.md#b2-r2-on-the-hill-missions)).

December 27 Codex

- **P4** [Labbot and Bumperbot passed four MuJoCo navigation missions](evidence/p4-static-flex-2026-12-26/README.md#wheel-integration-and-moving-missions-at-d0f1c8f4)
  on CELISCA floor 1 and the dataset hospital with both experimental options.
  The slowest moving clock ratio was 0.999832. Contact replays under implicitfast are pending.
- **R14.3** [Isaac and PyBullet delivered the F100 can in Display](evidence/r143-pro630-f100-2026-11-20/README.md#short-can-across-simulators-on-december-27).
  MuJoCo stopped after planning. Gazebo lost contact on lift. PyBullet Navigation lost
  contact during recovery. Revised control paths await repeat runs.
  [Carry feedback](../tutorials/myagv-pro.md#read-the-carry-feedback) now keeps interrupted
  load measurements. Isaac and Gazebo pressure centre readings await live checks.
- **R3.6** [Fetch and Ginger had six incomplete trials](evidence/r36-local-arm-bench-2026-12-27/README.md).
  The updated checker expects fresh command IDs at Stop and heartbeat expiry.
  Both local registrations still require complete motion and safety results.

December 27 Claude: **V13 the TurtleBots pass all 25 repeated missions; Husky passes 9 of 15.** The
TurtleBot 3 and 4 needed more distance from obstacles, and with it every goal ended within 0.21 m (limit
0.25 m). Husky passed 9 of 9 on MuJoCo, PyBullet and Isaac but 0 of 6 on Gazebo. There it turns about a point
0.2 m behind its centre, so it leaves its goal while turning to the final heading. The likely cause is
Gazebo's friction rule for sliding wheels; a small wheel-slip setting was to be tried (measured on December 31, see the newest entry). The matrix now has 495
of 524 cells passed ([results and cause](evidence/v13-failing-cells-2026-12-26/README.md#husky-on-gazebo-turns-about-the-wrong-point)).

December 27 Claude: **R12 ANYmal's walking policy is queued for more training.** It passes the drive
check on Isaac in 2 of 3 runs, because once it kept moving after the stop. It was trained when the model
weighed 53.8 kg; the model now weighs 30.4 kg. The new policy replaces it only if all three Isaac runs and
one MuJoCo run pass ([criteria](evidence/r12-anymal-r3-2026-12-27/README.md)).

December 27 Claude: **V13 TIAGo now passes its MuJoCo navigation missions, 3 of 3.** All goals ended within 0.16 m (limit 0.25 m). The wheel servo had been too weak for the friction in the wheels. TIAGo still turns too slowly on Isaac. A test of six possible causes gave no answer, because an error in my friction correction for EVE stopped TIAGo from starting. That error is fixed and the test is queued again. The matrix now has 491 of 524 cells passed ([results](evidence/v13-failing-cells-2026-12-26/README.md#tiago-on-mujoco-with-the-corrected-wheel-gain-december-27)).

December 27 Claude: **R10.6 the multi-leg robots passed 10 of 20 saved-map goals on relief.** MuJoCo passed 5 of 5, Isaac 3 of 5, Gazebo 2 of 5 and PyBullet 0 of 5. Three causes are corrected in the code. Isaac refused two robots because they started with their feet inside the relief. The Gazebo hexapod read its saved map turned by 90°, which also affects its earlier flat-floor goals. The robots slowed down too early before a goal. PyBullet runs at 0.06 times real time on relief; that is still open. A third round without PyBullet is queued ([results](evidence/r106-gait-terrain-nav-2026-12-26/README.md)).

December 27 Claude: **R3.6 EVE R3 now moves all its arm joints on MuJoCo and PyBullet, and the cause of its falls on Isaac is found.** Both arm screens passed 19 of 19 joints after the change to the base-motion check. On Isaac the wheels had taken over the zero friction of the base's rear ball, so the robot had no grip. Friction values no longer pass across moving joints. The Isaac round is queued; do not use EVE on Isaac before it passes ([results](evidence/r36-eve-2026-12-26/README.md)).

December 27 Claude: **V13 the B2 on the corrected map passes 5 of 6 missions on MuJoCo and 2 of 3 on Isaac.** One goal on MuJoCo ended 0.275 m off (limit 0.25 m) and one on Isaac 0.471 m off. On Isaac, localization jumped by half a metre while the robot turned on the spot, although its odometry was right. New localization settings for this room avoid that in replays of the recordings; they have not been driven yet. On MuJoCo the leg odometry jumped by 5 to 11 cm when a foot landed. It paired joint speeds with an attitude reading that was one sample old. With that corrected, large steps are rarer in replays, but the worst single jump is still 11 cm. A repeat of 12 missions is queued. The matrix now has 490 of 524 cells passed ([results and causes](evidence/v13-failing-cells-2026-12-26/README.md#the-b2-on-the-corrected-map)).

December 27 Claude: **R5.7 the first camera-guided round on a fixed arm stopped on a fault in the test script, not in the arm.** The 2F-85 on MuJoCo placed the cube twice, within 1 mm. Then the script sent the Home command with an outdated controller id, the arm stayed above the cube and the camera could not see it. The script now reads the current id first and reports Home only when it is measured. That round is queued again, and the other 19 use the fixed script ([details](evidence/r57-camera-arms-2026-12-26/README.md)).

December 27 Claude: **R12 a new A1 hill policy turns properly, and training can now run entirely on the GPU.** On the trainer's hills the policy reaches 0.98 to 1.18 of the commanded turn rate both ways; the deployed one hardly turns left at 0.5 rad/s. Forward it is 6 to 20 % too fast, where the deployed one is 3 to 16 % too slow, and sideways it is 64 % too fast. It did not fall. It is not adopted: the simulator hill missions are queued. The physics of the training now also runs on the GPU, with 2,048 robots instead of 512 in about the same time per iteration, so about four times the samples per hour. That has only been timed in short runs. The Go2 and G1 hill trainings moved to the GPU and are queued ([results](evidence/r12-slope-training-2026-12-26/README.md)).

December 26 Claude: **R12 legged training can use the Orin's GPU.** The installed torch was built for a newer driver, so it only ran on the CPU. A matching build now sits in its own directory. The policy update takes 0.37 s instead of 1.40 s, which should cut an iteration from 2.25 s to about 1.3 s; the physics stays on the CPU. A short run resumed from a CPU checkpoint, trained and exported. No full-length GPU run has been made, and the trainings already queued stay on the CPU ([how to](../tutorials/legged-policy-training.md)).

December 26 Claude: **R3.6 found why the PR2 and TIAGo are slow on Isaac: their own arms stop them.** The lab stops a base while its arm moves. On Isaac a held arm sways slightly when the base accelerates, and that counted as arm motion. All 51 sudden stops in two PR2 missions follow such a sway of at most 0.01 rad, as do 4 of 5 for TIAGo. The Isaac bridge now allows a small sway from the pose the arm had when driving began; a commanded arm still stops the base. Unit tests pass; the simulator round for both robots is queued (it has run since and confirms this for the PR2 only, see December 27) ([cause and criteria](evidence/r36-isaac-drive-hold-2026-12-26/README.md)).

December 26 Claude: **V13 four older failing cells repeated: one now passes, three do not.** The four-wheel-steer car passed its sideways goal 3 of 3 on Isaac. Bumperbot in the open office passed 4 of 6 on Gazebo and failed its one MuJoCo run, because AMCL lags in this nearly empty room. ANYmal's trained walk stopped cleanly in 2 of 3 runs. The vacuum failed all three CELISCA runs at 51 to 65 % cleaned: it reversed into the obstacle it was touching, and it reported stalls that were not real. The office localisation settings and both vacuum faults are changed, tested without a simulator only, and get new rounds with the same limits. The matrix still has 491 of 524 cells passed ([results and causes](evidence/v13-failing-cells-2026-12-26/README.md#four-older-failing-cells)).

December 26 Claude: **R3.6 the PR2 drives on its casters on MuJoCo, PyBullet and Isaac.** Navigation passed 3 of 3 on Isaac. It failed 3 of 3 on MuJoCo and 1 of 3 on PyBullet; in all four failures the robot's navigation settings were not installed, which was my mistake. The wrist rolls did not follow commands on MuJoCo and have a softer servo now. On Isaac the base reaches only about half the commanded speed; the cause is open. A repeat is queued ([results](evidence/r36-pr2-drive-2026-12-26/README.md)).

December 26 Claude: **R5.7 a camera that sees both tables, so an arm no longer needs simulator truth to pick the cube up from the second one.** The new map `arm_pick_place_two_view` has the tables and cube of the arm lab, with the overhead camera hung between the tables. The pose estimator is unchanged and accepted 300 of 300 ray-cast images from this view, at most 3.2 mm off. Twelve rounds of twenty camera-guided moves are queued for the FER with the 2F-85, the YuMi and the Panda on four simulators. No simulator result exists yet ([criteria](evidence/r57-place-camera-2026-12-26/README.md)).

December 26 Claude: **R9.1 the imported robots and worlds are traced to their real sources and licences.** The two datasets they came from have no licence, so their files were compared with the original repositories. Husky, ANYmal B, YuMi and EVE R3 are resolved, as are the small house, bookstore and office except for one world file each. Fetch may only be used non-commercially. The experiment rooms and the dynamic world have no licence at all. The hospital is resolved except for one model (`HOSPI`); 10 factory models are not traced. These models stay in the external store and are not redistributed ([report](evidence/r91-model-licences-2026-12-26/README.md)).

December 26 Claude: **R3.6 no walking policy for the NASA Robonaut 2 (decision, nothing run).** Its legs were built to climb handrails in weightlessness. A static calculation from its URDF shows it can stand on Earth, but on one leg it needs at least 261 of 330 N·m, on a foot patch of 8 × 13 cm and with joints limited to 1 rad/s. Training time goes to robots built to walk. Every other imported legged family has a walking variant except Valkyrie, whose first training is queued ([check](evidence/r36-r2-legs-2026-12-26/README.md)).

December 26 Claude: **R12 the second B2 hill policy walks forward twice as well but no longer backward; not adopted.** It achieves 0.81 of a 0.4 m/s forward command, against 0.37 for the deployed policy, and turns better on both sides. It stands still when told to go backward, sideways or at 0.2 m/s, and fell 3 times in 216 starts on 25° hills. Less entropy bonus stopped the growing noise that spoiled the first run. Queued: hill missions with this policy, and a third run in which some robots train with less noise (new option `--quiet-share`) ([measurements](evidence/r12-slope-training-2026-12-26/README.md)).

December 26 Claude: **R12 the policy trainer can now train left and right alike (implemented, experimental).** The hill measurements showed policies that turn well one way and hardly at all the other. Two new options, `--mirror-samples` and `--mirror-loss`, train on the mirror image of each sample or penalise the difference between the two sides. They work for all 11 trainable robots; a simulated Go2 and its mirror image move alike. No policy has been trained with them yet ([options](../tutorials/legged-policy-training.md#what-it-trains)).

December 26 Claude: **V13 Husky, TIAGo and corrected-map rounds measured; more repeats queued.** Husky passed 10 of 12 `nav_obstacle` missions (5 of 10 before) and TIAGo 3 of 9 (1 of 9 before), all three on PyBullet. On MuJoCo and Isaac TIAGo reached its goals but turned too slowly to finish; the MuJoCo wheel servo is fixed, the Isaac cause is open. Seven other robots passed 28 of 33 on the true-size map, against 27 of 28 on the old one: the oversized walls had hidden that the TurtleBot 3 and 4 kept too little distance from obstacles. Their margin and Husky's are now wider. The new map did not remove the 6 cm position offset, as I had expected. It comes from AMCL, which places map cells half a cell off, and is left in place. The support matrix still has 491 of 524 cells passed ([round](evidence/v13-failing-cells-2026-12-26/README.md)).

December 26 Claude: **R3.6 first EVE R3 round: driving works on two simulators, arms and Isaac did not (see the December 27 entry).** Navigation passed 3/3 on MuJoCo and 3/3 on PyBullet. On MuJoCo nine arm joints stopped part of the way, on PyBullet one ankle joint failed, and on Isaac the robot falls over at rest. The rule that stops an arm while the base moves now measures motion over 0.25 s on all three simulators, with the same limits. A repeat is queued ([results](evidence/r36-eve-2026-12-26/README.md)).

December 26 Claude: **R5.7 four more arms accept compound parts (implemented, experimental).** The 2F-85, UMI and 2F-140 grippers on the FER and the YuMi can be given the stepped, mesh-foot, arch and off-centre parts that only the Panda carried before. The 32 rounds are queued and have not run yet ([criteria](evidence/r57-compound-arms-2026-12-26/README.md)).

December 26 [Fetch and Ginger arm controls](../ASSET_EXTENSION_GUIDE.md#local-fetch-and-ginger-arm-controls).
The two remaining selectable families have fixed-base adapters for the
existing imports. Their original descriptions stay unchanged. Local screens
for MuJoCo, PyBullet and Isaac are queued. Each backend becomes selectable
only after its own successful screen. Neither bench drives or walks.

December 26 Claude: **R5.7 repeated camera-guided grasps can now be run on five fixed arms (implemented, experimental).** Until now only the URDF Panda had used the overhead camera, one move at a time. The new check picks the cube ten times from random poses with the 2F-85, UMI and 2F-140 grippers, the YuMi and the Panda. The 20 rounds are queued and have not run yet ([criteria](evidence/r57-camera-arms-2026-12-26/README.md)).

December 26 Claude: **R12 the first two hill policies failed and are not used (experimental).** The B2's got worse as its training noise grew, and the A1's learned to stand still. The Go2's rough-terrain network turned out to walk the A1 without training, so the next A1 run starts from it. New B2, A1, Go2 and G1 runs with less noise are queued ([details](evidence/r12-slope-training-2026-12-26/README.md)).

December 26 Claude: **R3.6 the PR2 can drive in any direction and move its arms (implemented, experimental).** Its four steered casters have two driven wheels each. The lab adds torque at the shoulders for the arm springs that the source model leaves out. The rounds on MuJoCo, PyBullet and Isaac are queued and have not run yet ([details](evidence/r36-pr2-drive-2026-12-26/README.md)).

December 26 Claude: **PyBullet no longer drops some robots at the start (fixed).** The spawner measured the lowest point of a robot from boxes that can be larger than the robot. TIAGo started 10 cm above the floor and Stretch 3 2 cm; the new PR2 would have started 23 cm above it. The effect on earlier rounds is not known.

December 26 Claude: **V13 causes found for two older failures (fixed, repeats queued).** The vacuum left most of one CELISCA room uncleaned because it dropped every path it could not reach during a few seconds in a corner; it now tries them again at the end. The `simple_office` map drew the few objects the lidar sees 10 to 16 cm too large; it is redrawn at 0.05 m. Three repeats of the four-wheel-steer crab goal and of the ANYmal stop on Isaac are in the same queue, without changes ([plan](evidence/v13-failing-cells-2026-12-26/README.md#four-older-failing-cells)).

December 26 Claude: **R12 the lab trainer can train NASA's Valkyrie to walk (implemented, experimental; no usable policy yet).** The first training was stopped at iteration 829: the robot stays up, but it runs forward at 1.1 to 1.4 m/s for most commands, also when told to stand. A second training is queued that rewards getting closer to the command from further away. The policy will move the 12 leg joints; the upper body is locked with the arms lowered, and its mass is kept. No walking configuration for Valkyrie was found in the open, so the servo gains are Unitree's H1 gains times three. Without a policy the robot stays up for about 1.5 s ([details](evidence/r12-valkyrie-walk-2026-12-26/README.md)).

December 26 Claude: **R3.6 the complete NASA Valkyrie can move its joints (implemented, experimental).** All 58 limited joints get lab servos at their source effort. The robot hangs by its pelvis, 0.23 m clear of the floor, because no walking or balance controller exists for it. Torso pitch can reach its limit when the robot leans fully forward with both arms out. The PyBullet and Isaac screens passed: every joint moved and came back, and Stop and a lost heartbeat held it still. The MuJoCo screen timed out because the fixed pelvis collided with its own hips and torso. That is fixed, and the repeated MuJoCo screen passed on December 27 ([details](evidence/r36-valkyrie-2026-12-26/README.md)).

December 26 Claude: **R3.6 the EVE R3 wheeled humanoid can drive and move its arms (implemented, experimental).** It stands on two wheels and a rear ball, so it needs no balance controller; the older note that it does was wrong. Its motor limits are lab values. The first round has run, see the newer entry above ([details](evidence/r36-eve-2026-12-26/README.md)).

December 26 Claude: **V13 occupancy maps drawn too large (fixed).** The arena generators drew each side of an obstacle 5 to 10 cm too far out. In 28 wheeled missions the estimated position was off by 6 cm on average, to the same side. Fifteen maps are redrawn and a test compares them with their worlds. The round on the new map has since run: the offset has another cause (see the entry above).

December 26 Claude: **V13 nine wheeled robots on `nav_obstacle` with their own speed limits: 33 of 47 missions pass.** Seven robots passed 27 of 28 on four simulators. Husky passed 5 of 10 and TIAGo 1 of 9; faults found in both are fixed and their repeat is queued ([results](evidence/v13-failing-cells-2026-12-26/README.md)).

December 26 Claude: **R10.6 saved-map goals on relief for the multi-leg robots (implemented, experimental).** Two walled relief rooms (8 mm and 40 mm) give the lidar something to map, and the gait workload can now walk in terrain mode. A first round was stopped after 10 of 20 cases: the octopod reached its goal in both rooms on MuJoCo, and the rest failed. The centipede read its own trunk pitch as a ramp, the PyBullet test armed before the feet had settled, and Nav2 stopped the walkers 0.09–0.16 m short. All three causes are corrected; the full round has run since, see the December 27 entry. [Results](evidence/r106-gait-terrain-nav-2026-12-26/README.md).

December 26 Claude: **R5.9 a two-room fetch lab, so the block has to go through a door (implemented, experimental).** `mobile_fetch_lab_rooms` puts the drop table in a second room behind a 1.0 m doorway that lies beside the direct route. The map, its MuJoCo world and its GUI entry are in place and pass their file tests. The rounds ran on December 27 (see the entry above).

December 26 new controls. The NASA R2's upper bodies and one PR2 variant have lab
servos on a fixed base, and the FER has a wider gripper, the Robotiq 2F-140;
their first rounds are in the entries above. The multi-leg robots have their own
relief limits and a 40 mm relief world, not measured yet
([roadmap R10.6](../../ROADMAP.md)).

December 26 odometry fix. PyBullet published the velocity of the centre of
mass as the base velocity, so robots that turn beside it reported a false
sideways speed. After the fix the Stretch 3 reached its goals on the same six
seeds (3 of 6 before), and the affected cells passed 8 of 8
([results](evidence/v13-failing-cells-2026-12-26/README.md)).

December 27 MuJoCo performance. [Headless Navigation at rest](evidence/p4-static-flex-2026-12-26/README.md#december-27-ros-clock-and-labbot-contacts)
measured 1.000 RTF to three decimals for both Labbot and Bumperbot on
CELISCA floor 1 and dataset hospital with the [experimental GUI option](../tutorials/gui-quickstart.md#experimental-mujoco-speed-option).
Labbot initially measured 0.610 and 0.301 respectively. Two independent
1,600-step Labbot replays matched motion, forces and contacts exactly.
The [moving trials](evidence/p4-static-flex-2026-12-26/README.md#moving-navigation-at-62f45550)
measured 0.998911–1.000001 RTF. Both robots passed on CELISCA.
Bumperbot passed on hospital. Labbot aborted both hospital goals.

December 27 F100 update. [MuJoCo completed a two-table can delivery](evidence/r143-pro630-f100-2026-11-20/README.md#two-table-pickup-and-scan-based-placement)
in 228.63 s with both laser plans verified. The delivery used simulator
height. A separate flat-floor calibration now supplies height with a
1 mm safety check. [MuJoCo delivered the can again](evidence/r143-pro630-f100-2026-11-20/README.md#calibrated-height)
in 227.95 s with this calibration. The [Gazebo retry](evidence/r143-pro630-f100-2026-11-20/README.md#harmonic-alignment-window)
stopped during alignment before testing the stronger grip.

December 26 F100 update. [MuJoCo completed a scan-based placement](evidence/r143-pro630-f100-2026-11-20/README.md#planning-placement-from-the-delivery-scan)
in 243.26 s. The stopped scan set the arm planner's planar base pose.
The controller recorded 1,780 bilateral pad measurements and verified
withdrawal. That run used simulator feedback for pickup. The new
[two-table fit](evidence/r143-pro630-f100-2026-11-20/README.md#two-table-pickup-geometry)
uses the laser for the pickup arm plan as well. Simulator height and
safety checks remain. The December 27 run above exercised both fits.
[Gazebo Display](evidence/r143-pro630-f100-2026-11-20/README.md#harmonic-short-can)
lost right pad contact while lifting the can. The new can-specific
closure settings still need a live delivery.

December 23 result reviewed December 26. [PyBullet delivered the short can](evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-short-can)
in the walled lab in 507.22 s with a 42 mm lift. The GUI marks the recorded
Navigation run for this room. The run predates the new placement planner,
which uses the stopped delivery scan for horizontal position and heading.
The [guide](../tutorials/myagv-pro.md#read-the-carry-feedback) explains how
to read the new contact and chassis measurements separately.

December 26 documentation check. Every documented `ros2 launch` command (66)
now [comes up and stops cleanly](evidence/v13-documented-launches-2026-12-25/README.md),
and 89 documented nodes and tools start or print their help. This is a
start-up check, not a mission result. It found defects that are now fixed:
asking for RTAB-Map in localization mode silently ran AMCL (the launch now
refuses, and the GUI does not offer it), the two laser detection nodes crashed
on their first detection, two point-cloud nodes crashed on Gazebo's empty
pixels, and three tutorials had wrong commands.

December 24 Panda update. The URDF Panda picks up a [can lying on its
side](evidence/r57-can-side-2026-12-24/README.md) and places it 3/3 on MuJoCo,
PyBullet, Isaac and Gazebo, within 3.5 mm of the table centre. This needed a
rolling resistance for the can, grasp contacts in MuJoCo, and one shared
drive for both fingers in Gazebo. Ten regression runs with the Panda's other
parts passed on Gazebo and MuJoCo. In Gazebo the can still rolls 6-15 mm
when the open hand arrives; the cause is unknown.

The Panda also [repeats moves to random targets](evidence/r57-repeat-offcentre-2026-12-24/README.md):
ten with the cube and ten with an off-centre part on each of the four
simulators. All 80 ended within 10 mm and 5 degrees (the worst was 7.9 mm, on
PyBullet). One round and one seed per case.

A second gripper type works too: the [Robotiq 2F-85 on the FER](evidence/r57-robotiq-pick-place-2026-12-24/README.md)
made the same ten cube moves on each simulator, 40 of 40 within 2 mm.

December 23 F100 update. MuJoCo and PyBullet Navigation use the map
transform during approach, then the table laser. The [two interrupted
PyBullet runs](evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-centerline-dropout)
led to a change in the F100 scan angles. The [open-room retry](evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-localized-delivery)
completed loaded Nav2 handoff, laser docking at both tables and verified
withdrawal in 513.11 s. In a separate [MuJoCo can delivery](evidence/r143-pro630-f100-2026-11-20/README.md#short-can-in-the-walled-room),
the robot measured the can before driving and again after docking.
It lifted 46.8 mm and completed delivery and withdrawal in 232.39 s.
Peak movement relative to the chassis reached 24 mm during transport.
Three earlier attempts stopped before delivery.

December 21 F100 update. [Laser docking](evidence/r143-pro630-f100-2026-11-20/README.md#laser-docking-in-navigation)
now steers the final 12 cm in experimental MuJoCo and PyBullet Navigation.
MuJoCo completed the open-room route in 235.93 s, with 0.72 mm pickup
and 2.44 mm delivery differences between the laser estimate and simulator
at rest. In the [walled room](evidence/r143-pro630-f100-2026-11-20/README.md#walled-approach-and-reverse-travel)
MuJoCo began tracking each edge over 60 cm from the goal and reversed
using the laser after pickup and placement. Both runs verified withdrawal.
Earlier runs below used simulator-assisted docking.
[Gazebo Harmonic Display](evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-gazebo-harmonic)
completed the open-room camera delivery in 558.25 s after the controller
limited shaft deflection and waited for the flange to settle. The
lift was 45.2 mm and withdrawal was verified. Each simulator now has at
least one recorded overhead pickup and delivery for this block.

December 21 F100. [MuJoCo overhead pickup](evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-mujoco)
completed both Navigation rooms and the walled Display route with
verified withdrawal. The GUI can preview the overhead view while the
base camera stays live. With the original AMCL settings the handoff
scan error was 4.9 mm in the walled room and 123.0 mm in the open
room. With the new open-room beam profile, the [MuJoCo rerun](evidence/r143-pro630-f100-2026-11-20/README.md#open-room-laser-model)
measured 6.2 mm at handoff. Final docking still uses simulator feedback.
The [Isaac open-room Display delivery](evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-isaac)
used overhead RGB-D to align the jaws, lift the block 47.4 mm and
place it with verified withdrawal. Isaac used direct drive.
The [F100 guide](../tutorials/myagv-pro.md#measure-the-pickup-with-the-overhead-camera)
explains its camera slot and topic names.

Both [PyBullet Navigation deliveries](evidence/r143-pro630-f100-2026-11-20/README.md#december-21-pybullet-navigation)
using simulator object poses completed with verified withdrawal. The
walled variant reduced AMCL error at the handoff scan from 128.7 to
19.6 mm in this pair. Final docking used simulator feedback. The
[overhead camera](../tutorials/myagv-pro.md#measure-the-pickup-with-the-overhead-camera)
has a live preview and a separate stream from the onboard camera.
The first camera-guided run stopped at 39.0 mm of lift. The
[retry](evidence/r143-pro630-f100-2026-11-20/README.md#overhead-pickup-in-pybullet)
required 1 N on each pad before lift and completed the walled-room
delivery and withdrawal in 518.96 s.
The [open-room camera delivery](evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-open-room-delivery)
completed in 511.91 s after the object feedback and acceleration fixes.
AMCL error at the handoff scan was 8.0 mm with the beam model.

December 20 F100. [Gazebo Harmonic and Isaac](evidence/r143-pro630-f100-2026-11-20/README.md#december-20-deliveries)
completed the experimental short-block GUI delivery using direct drive
and simulator poses. Both blocks stayed on the support through withdrawal.
[PyBullet Navigation](evidence/r143-pro630-f100-2026-11-20/README.md#pybullet-navigation-delivery)
completed a 549.48 s delivery with a loaded Nav2 handoff and direct
docking. AMCL position error was 141 mm at handoff. The final alignment
used simulator feedback.

December 25 Claude, latest: **V4 legged navigation on generated terrain, repeated on a corrected map (implemented, experimental).** The navigation map of every generated terrain was mirrored north-south; the generator is fixed and the maps are regenerated. Terrains you generated before December 25 must be generated again. On the 25 degree map the Go2 passes 28/32 missions to eight goal pairs about 0.3 m from a blocked slope (11/16 before) and 6/6 at goals of its own. The gain comes from checking each planned path again: Nav2's planner returned paths up to 0.1 m beside the ones it had checked. The four failures are two goal pairs on MuJoCo. The A1 and G1 stall on steep slopes and need the 15 degree map (G1 5/6, A1 5/9). The B2 passes 7/9 on MuJoCo and 2/6 on Isaac, where it can slide back after it stops on a slope. Flat ground 8/8, measured before the path check. [Receipt](evidence/v4-terrain-nav-moe-2026-12-25/README.md).

December 25 Claude: **R5.9 the Stretch 3 also carries the block over uneven ground with Nav2 driving (implemented, experimental).** 3/3 on PyBullet and 3/3 on Isaac in Navigation mode, placed within 5 mm of the plan. The first round failed on both because AMCL was up to 0.35 m off: this nearly empty map lacked the settings the flat open lab has. The robot now asks Nav2 for its paths before moving and refuses if they cross ground that is too steep. Nav2 does not plan around such ground. [Receipt](evidence/r59-uneven-nav2-2026-12-25/README.md).

December 25 Claude: **R5.9 the Stretch 3 carries a block over uneven ground on PyBullet and Isaac (implemented, experimental).** 4/4 on each, Display mode, over 35 mm bumps with grades up to 4 degrees; the block lands within 5 mm of the plan. TIAGo stops at the foot of the rise on MuJoCo, PyBullet and Isaac, so it now refuses this ground before moving. The carry check no longer reads a tilted base as a slipping block. [Receipt](evidence/r59-uneven-fetch-2026-12-25/README.md).

December 25 Claude: **R5.7 the UMI gripper on the FER picks and places on all four simulators (implemented, experimental).** 70/70 cube moves to random targets, Display mode, with four seeds on Gazebo and one elsewhere. Errors stay under 1 mm except on Gazebo, where the cube slips along the pads while the arm moves and lands up to 4.3 mm off. The cause of that slip is unknown; narrowing the finger coupling did not help. The first Gazebo round failed because the grip friction ignored fingers that close towards higher positions. [Receipt](evidence/r57-umi-pick-place-2026-12-25/README.md).

December 24 Claude: **R5.7 the YuMi's right arm picks and places on all four simulators (implemented, experimental).** 40/40 cube moves to random targets, at most 1.6 mm off, Display mode. The left arm stays parked. Two earlier Gazebo rounds failed: the finger plugin refused a gripper that starts fully open, and the finely meshed fingers slowed Gazebo about five times on contact. The fingers now collide as boxes there. Re-checking the Robotiq 2F-85 on Gazebo then showed its cube creeping along the pads (failed moves with seeds 1 and 2). A blocked gripper let its joints drift 5 mrad apart; with that fixed, four seeds pass 40/40 within 0.4 mm. [Receipt](evidence/r57-yumi-pick-place-2026-12-24/README.md).

December 24 Claude: **R5.7 the Panda places parts more accurately on Isaac.** Gravity compensation is now on for this arm there. Over ten cube moves and ten off-centre moves the worst error fell from 6.7 to 0.6 mm, and the arm settles at Home. The can and both mesh-foot parts still pass, one run each. [Receipt](evidence/r57-panda-isaac-gravity-2026-12-24/README.md).

December 24 Claude: **R5.7 the Robotiq 2F-85 on the FER picks and places on all four simulators (implemented, experimental).** 40/40 cube moves to random targets, at most 2.0 mm off, Display mode. Its pads travel on an arc, so grasps are now planned at the gap that holds the object. Three earlier sets of rounds had failures. The fixes were in the pick-place node (when a close counts as finished), Isaac gravity compensation for this arm, and finger inertia and stiff couplings on MuJoCo. One MuJoCo joint fault is unexplained and has not recurred. The Panda, TIAGo and Stretch 3 passed rechecks with the changed node. [Receipt](evidence/r57-robotiq-pick-place-2026-12-24/README.md).

December 24 Claude: **R5.7 the Panda repeats placements to random targets and handles an off-centre part (implemented, experimental).** 80/80 moves within 10 mm and 5 degrees across MuJoCo, PyBullet, Isaac and Gazebo, Display mode. Gazebo first dropped or swung the part. Its joint controller jumps to each reference in one step, and its contacts have no torsional friction. The Panda now uses a lab servo and an added grip friction there; its MuJoCo finger pads are firmer. Six earlier Panda scenes still pass on Gazebo and MuJoCo. [Receipt](evidence/r57-repeat-offcentre-2026-12-24/README.md).

December 24 Claude: **R5.9 the Stretch 3 fetch passes with Nav2 in the open fetch lab (implemented, experimental).** 3/3 on PyBullet and 3/3 on Isaac: camera pickup, loaded Nav2 leg, placement 0.2-5.8 mm from the plan and withdrawal in `mobile_fetch_lab`, which has no walls. A beam-model AMCL overlay for this robot and map keeps the estimate within 53 mm of truth; before it was 0.3 m off and Nav2 refused to plan. Docking and withdrawal still steer by the simulator's pose. [Receipt](evidence/r59-stretch-open-nav2-2026-12-24/README.md).

December 24 Claude: **R5.2 the Go2 and the G1 get up after a fall and walk on (implemented, experimental).** The Go2 got up in all 18 falls on MuJoCo, Isaac and Gazebo; on December 23 three of 18 MuJoCo falls ended on the ground. The G1 got up in all 22 falls on MuJoCo and Isaac, using an open-source policy (g1-getup-rl, MIT). The controller now tries again after 5 s on the ground; from its front the G1 always needs that. All runs were on a flat, empty floor. The work also showed that Isaac had been running the G1 without most of its collision shapes, because its mesh paths were relative; that is fixed. [Go2 receipt](evidence/go2-get-up-backends-2026-12-24/README.md), [G1 receipt](evidence/g1-get-up-2026-12-24/README.md)

December 24 Claude: **R3.6 Barkour v0 and vB, ROBOTIS OP3 and ToddlerBot 2XC walk (implemented, experimental, MuJoCo Display only).** The Barkours and the OP3 use policies trained in this lab. ToddlerBot uses the policy its project publishes. All 12 walking screens and 44 tracking runs finished without a fall. The Barkours follow commands of 0.25 m/s and more. At 0.12 m/s, v0 stands still and vB hardly reverses. OP3 hardly sidesteps, and ToddlerBot curves while walking. OP3 learned to walk only after the trainer got a gait clock; three earlier runs just stood. [Receipt](evidence/r36-last-walkers-2026-12-24/README.md)

December 23 Claude: **R3.6 Spot, ANYmal B and ANYmal C walk (implemented, experimental, MuJoCo Display only).** They use the policies NVIDIA publishes for Isaac Lab, on the Menagerie models. All 9 walking screens and 33 tracking runs finished without a fall. ANYmal C follows commands best. Spot ignores 0.12 m/s and sideways commands, and ANYmal B hardly turns on the spot. The feet had to be made firm, because Menagerie's soft feet let the shins drag. The policies read the simulator's true base velocity, so this says nothing about hardware. [Receipt](evidence/r36-isaaclab-policies-2026-12-23/README.md)

December 23 Claude: **R3.6 Adam Lite, Fourier N1, a soccer robot and two drones move (implemented, experimental, MuJoCo Display only).** Adam Lite and Fourier N1 walk with their vendors' policies. The robot soccer kit drives, and the Skydio X2 and Crazyflie 2 fly, with lab controllers. All 9 walking and driving screens finished without a fall, and all 6 flight screens passed. Adam Lite reaches only 60 to 70 % of the commanded speed, turns at about half, and steps 0.54 m forward when it starts. The drones use the simulator's true pose and have no PX4, so this says nothing about real flight. [Receipt](evidence/r36-native-motion-2026-12-23/README.md)

December 23 Claude: **R3.6 five more robots walk with published policies (implemented, experimental, MuJoCo Display only).** Apptronik Apollo, Berkeley Humanoid, Unitree Go1 and G1 and Booster T1 use the joystick policies of MuJoCo Playground (Apache-2.0) on the models they were trained on. 15 of 15 walking screens finished without a fall. G1 drifts forward at 0.13 m/s with no command, Go1 ignores very slow commands and hardly turns on the spot, and Apollo steps 0.79 m forward when it starts. The policies read the simulator's true base velocity, so this says nothing about hardware. [Receipt](evidence/r36-playground-policies-2026-12-23/README.md)

December 23 Claude: **R5.3 the Berkeley Humanoid Lite holds turns and long walks (implemented, experimental, MuJoCo only).** The upstream policy stops turning after two seconds. The default is now an open-source fine-tune of it (firefighter `f3_v1`, MIT) with a small lab correction. It holds a 0.3 rad/s turn either way for 60 s and walks at 0.25 m/s for 40 s (3/3). It fell once in 17 walk starts, for a reason not found, and barely walks backwards. [Receipt](evidence/r53-bhl-fork-policy-2026-12-23/README.md)

December 23 Claude: **R5.2 the Go2 climbs stairs, turns on the spot and has a new default walk policy (implemented, experimental).** `go2_moe_cts`, from the open-source go2_rl_lab (MIT), climbs five 18 cm steps without seeing them, and walks down the other side: MuJoCo passes, Isaac 6/6, Gazebo 6/6. The previous default, `go2_himloco`, climbed none. It also turns on the spot on all three simulators and passes the Nav2 obstacle mission 9/9, so it is now what the Go2 launches with. In MuJoCo it got up and walked again after 15 of 18 falls; three times it stayed down. [Stairs](evidence/go2-stairs-backends-2026-12-23/README.md), [driving and Nav2](evidence/go2-moe-cts-walk-2026-12-23/README.md)

December 23 Claude: **R5.8 the Shadow DEX-EE hand on PyBullet and Isaac, on the bench and on an arm (implemented, experimental).** Built from MuJoCo Menagerie's model (Apache-2.0): three fingers, 12 joints. On the bench it grasps, lifts, holds and releases the 40 mm block, PyBullet 3/3 and Isaac 3/3. On a UR10e it carries the block 0.3 m and places it within 2.4 mm of the target, PyBullet 3/3 and Isaac 3/3. From the GUI's **Run transport** it passes once on each simulator (0.6 and 3.1 mm), and **Stop transport** holds the arm mid-carry. All six bench hands now run on both simulators. No contact force is measured. [Bench round](evidence/r58-dexee-urdf-2026-12-23/README.md), [transport round](evidence/r58-dexee-arm-transport-2026-12-23/README.md)

December 23 Claude: **R5.8 the UMI gripper on PyBullet and Isaac, on the bench and on an arm (implemented, experimental).** Built from MuJoCo Menagerie's model (MIT), the first bench hand with sliding fingers. On the bench it grasps, lifts, holds and releases the 40 mm block, PyBullet 3/3 and Isaac 3/3. On the Franka FER it carries the block 0.3 m and places it within 0.8 mm of the target, PyBullet 3/3 and Isaac 3/3. From the GUI's **Run transport** it passes once on each simulator (0.2 and 0.9 mm), and **Stop transport** holds the arm mid-carry. The first two Isaac bench runs never started: the lab's spawner read the slides' 0.1 kg armature as a hinge's and refused the robot. No contact force is measured. [Bench round](evidence/r58-umi-urdf-2026-12-23/README.md), [transport round](evidence/r58-umi-arm-transport-2026-12-23/README.md)

December 23 Claude: **R5.8 the Robotiq 2F-85 gripper on PyBullet and Isaac, on the bench and on an arm (implemented, experimental).** Built from Robotiq's own description (BSD-3-Clause): one motor drives six joints. On the bench it grasps, lifts, holds and releases the 40 mm block, PyBullet 3/3 and Isaac 3/3. On the Franka FER it carries the block 0.3 m and places it within 0.5 mm of the target, PyBullet 3/3 and Isaac 3/3. From the GUI's **Run transport** it passes once on each simulator (0.4 and 0.6 mm), and **Stop transport** holds the arm mid-carry. Isaac first passed the bench only 2/3: PhysX makes a coupled joint only as stiff as its links are heavy, so the light linkage gave way. A declared joint armature fixed it. No contact force is measured. [Bench round](evidence/r58-robotiq-urdf-2026-12-23/README.md), [transport round](evidence/r58-robotiq-arm-transport-2026-12-23/README.md)

December 23 Claude, night: **Go2 walk policies compared (measured, default unchanged).** The lab-trained `go2_walk_r3` turns on the spot on MuJoCo, Isaac and Gazebo, which the default `go2_himloco` does not on Isaac or Gazebo. Its Nav2 mission passed 3/3 on MuJoCo, 3/3 on Gazebo and only 1/3 on Isaac, where it drifts sideways into the obstacle beside the start. himloco stays the default; r3 is a launch option ([round](evidence/r52-go2-policy-2026-12-23/README.md)).

December 23 Claude, late night: **P9 Isaac robots load at their source mass (implemented, measured).** PhysX invents a mass for a link without an inertial: 17 of 98 profiles were too heavy, ANYmal by 40 kg. All 17 now match their description. ANYmal, which did not move on Isaac, now walks (0.31 m/s of 0.4, turn 0.94 of 1.0 rad/s), but reverses at half speed and creeps after Stop. The A1, Go2 and B2 keep their walk-screen verdicts, so the Go2 still fails its turn in place. Three vacuum jobs and the A1, Go2 and B2 Nav2 missions pass, one run each. The KUKA iiwa (6 kg heavy) and TIAGo (0.26 kg light) do not match. This completes P9 on the three URDF backends. [Round](evidence/p9-isaac-source-mass-2026-12-23/README.md)

December 23 Claude, night: **R5.8 the Allegro hand carried by an arm on Isaac and PyBullet, and a GUI button for all three transports (implemented, experimental).** The Allegro on the Franka FER carries the bench block 0.3 m and sets it down: Isaac 3/3, PyBullet 3/3, with one grasp for both that puts nothing under the block. The runner had dropped the block on Isaac because it sent no heartbeat while it planned; the 0.5 s watchdog then held the fingers at their measured angles, which removed the squeeze. The runner now keeps the heartbeat during planning and the watchdog is unchanged. The LEAP and Shadow transports pass again on this runner, one run per backend each. The arm page has a "Block transport" panel that runs and stops the judged cycle; from the real window it passed one full cycle each for the Allegro (PyBullet, Isaac), LEAP and Shadow (PyBullet), and a Stop during the carry left the arm still. The LEAP and Shadow have not been run from the GUI on Isaac. [Round](evidence/r58-allegro-arm-transport-2026-12-23/README.md)

December 23 Claude, evening: **P9 MuJoCo robots load at their source mass, and Husky gets its tyre friction.** MuJoCo's URDF importer drops the inertia of a robot's root and of every link fixed to it and infers a mass from the shapes; 54 of 158 profiles ran at a wrong mass, and none of the 149 free-moving ones differs now. Better: Husky follows its commands and ANYmal walks in every phase. Worse: the A1 sits on its 0.70 forward limit (1/3 pass, 3/3 before) and the Go2, which already failed the turn in place, turns less. Three vacuum jobs and eight Nav2 missions pass, one run each. [Round](evidence/p9-mujoco-source-mass-2026-12-23/README.md)

December 23 Claude, later: **P9 PyBullet robots at the mass their description authors (implemented, measured).** Bullet gives every URDF link without an inertial 1 kg. Of the 97 PyBullet profiles that load, 70 were too heavy; 11 already declared a fix, the other 59 change now. The oomwoo vacuum had weighed 12.58 kg instead of 3.58. The spawner now loads every profile at its source mass. Before and after on the same build: the Kinova arm screen went from 0/3 to 3/3 (its unexplained joint-4 overshoot was a phantom kilogram at the end effector) and the ROS 2 hexapod's saved-map route from 1/3 to 3/3. The oomwoo, the TurtleBots and Bumperbot now follow arcs at the commanded yaw rate and stop turning on Stop. Nothing got worse. The three PyBullet vacuum jobs and the four Bumperbot and LabBot Nav2 missions pass at the source mass, one run each. MuJoCo's related fault is fixed too (next paragraph up). [Round](evidence/p9-pybullet-source-mass-2026-12-23/README.md)

December 23 Claude: **R5.8 the LEAP and Shadow hands carried by an arm on PyBullet and Isaac (implemented, experimental).** The LEAP rides on the Franka FER. The Shadow rides on a Universal Robots UR10e, because it weighs 4.67 kg and the FER carries 3. The UR10e is written from Universal Robots' own description data (BSD-3-Clause, a new pinned source). Each arm picks the bench block off one support, carries it 0.3 m, sets it down, releases it and returns home. LEAP: Isaac 6/6, PyBullet 3/3 (placed within 1.7 mm of the target, release at most 2.1 mm). Shadow: Isaac 7/7, PyBullet 3/3 (placed within 3.6 mm), but its release is thin on Isaac, 3.9-4.7 mm against the 5 mm limit. The LEAP now has one grasp for both backends: the thumb swings in unflexed, the fingers fold, the thumb flexes last. Two faults were found on the way. First, PyBullet gave every link without an inertial 1 kg, so the bench LEAP, the bench Allegro and the Allegro on the FER had been 5, 2 and 3 kg too heavy. At their source mass all pass 3/3 again, and the older receipts carry a correction. The same fault affects 40 of the 135 installed PyBullet profiles (roadmap P9). Second, the transport runner sampled the arm while it still swung, and one Isaac Shadow cycle failed at the place and release. It now waits until the arm stands still, and the passing transports were repeated with it. The Allegro's set-down on Isaac and a GUI action remain. [Shadow round](evidence/r58-shadow-arm-transport-2026-12-23/README.md), [LEAP round](evidence/r58-leap-arm-transport-2026-12-23/README.md), [source mass](evidence/r58-hand-source-mass-2026-12-23/README.md)

December 21 Claude, evening: **R5.8 arm transport for the bench hands (implemented, experimental; PyBullet 3/3, Isaac 0/1).** The bench Allegro now rides on an arm. The arm is the Franka FER (the Panda) written from franka_description 2.9.0's own data (Apache-2.0, a new pinned source); the lab's robot-assets Panda has an unresolved licence and older inertials. A 10 mm lab adapter plate holds the hand level in its bench orientation, so the bench grasp keeps its pose to the block (`asset_allegro_fer`, fixture `allegro_fer_transport`: two 30 mm posts 0.3 m apart). A new planner, `hand_transport`, plans the arm on the arm planner's kinematics: approach, descent, lift, clear, carry, lower, raise, home. It plans from the measured finger angles and block, searches for a set-down that keeps the hand 3 mm off the place post, and counts only hand-against-arm self-contacts. The runner (`scripts/hand_transport_cycle.py`) adds a bounded steady-state bias to the arm targets: Isaac's arm sags 3.5-7 mrad under the hand. PyBullet 3/3: the block is carried 0.301 m, placed 1.1-1.2 mm from target, released with 1.8-2.0 mm of motion. Isaac 0/1: the bench Isaac grasp pinches the block between the thumb and the middle finger, whose tip hooks below the block against the post. It lifts and carries, but no set-down onto a post clears that fingertip, and the closing shove (11.6-15.1 mm) is less repeatable than on the bench. An Isaac transport grasp remains. Twenty-six development cycles found the rules, among them a finger stopped by the post creeping under the block during a long carry, and a joint move home tilting the open hand through the block just released. [Round](evidence/r58-arm-transport-2026-12-21/README.md)

December 21 Claude, later: **R5.8 the Shadow Hand on Isaac 3/3 (implemented, experimental).** The Isaac finger sag was PhysX, not the grasp: an in-air probe reproduced it with no contacts, gravity was the only load, and 64 solver iterations only halved it. The drives were set as declared but did not converge on the light chain (a 17 g middle link under a 120 g distal). Isaac articulations now take a declared joint armature (`isaac_joint_armature`), and the Shadow declares the MuJoCo Menagerie hand's own 0.0002 kg m² on every joint: Home then holds within 0.014 rad (was 0.25). With the servos holding, the thumb tip still missed the block, so Isaac has its own grasp: the thumb tip flexed to 0.05 in the squeeze (`shadow_bench.grasp_stages`), screened on Isaac without ROS over 1 mm block offsets (5/5). Lab cycle on Isaac 3/3 (rise 49.1-49.2 mm, hold tilt 0.039-0.042 rad, release 2.8-3.0 mm); PyBullet keeps the bench grasp, 3/3. [Round](evidence/r58-shadow-isaac-hold-2026-12-21/README.md)

December 21 Claude: **R5.8 the Shadow Hand on PyBullet (implemented, experimental; Isaac fails).** The open-source Shadow Hand E3M5 right (dex-urdf, Apache-2.0) is the third URDF hand on the lab bench (`asset_shadow_bench`, fixture `shadow_bench`). It has 24 source joints with J1 and J2 independent, as the URDF has them, and the source's own world link is dropped. It grasps a 30 mm, 100 g block, lifts it 5 cm, holds it 3 s, sets it down and releases it: PyBullet 3/3, judged by truth (hold tilt 0.049-0.061 rad, release 3.8-4.1 mm against the 5 mm limit), Isaac 0/3. The grasp is a tripod: every digit first takes a pre-shape 10 mm outside the block, then the first and middle fingertips and the thumb squeeze together. Closing the fingers first pushed the block off its post. PyBullet needs 400 solver iterations: at the default 50, the 2 N·m finger motors delivered about 0.02 N·m and the light finger chain sagged 0.6-0.9 rad. The first lab runs found the whole hand falling at spawn. The massless-frame option gave the bench's empty `world` root a tiny mass, which sets a welded robot free in Bullet. It now leaves such a root static; no other robot is affected. On Isaac the grasp closes but the block never rises. The finger servos sag there (J2 0.27-0.29 rad at Home), and the thumb does not load the block. Thirteen Isaac candidates failed, including 10× stiffer finger servos (reverted) and deeper thumb targets; an Isaac grasp remains. [Round](evidence/r58-shadow-urdf-2026-12-21/README.md)

December 20 Claude: **The Stretch 3 measures the block in its jaws with the gripper D405 before the place (implemented, experimental).** In camera mode the place used to come from the block's planned offset in the jaws, and the carry had slid two PyBullet blocks 7-10 mm. Now a held look at the drop table fits the block's top face in the gripper D405, and the place is planned from that. The D405 is a new wrist camera on the PyBullet and Isaac bridges (`sensor_config` `wrist_camera_*`, rendered only for subscribers). The grasp sits 35 mm above the block's centre so the D405 sees the top face. A top edge hidden by a finger is completed from the open edge. Display passed 3/3 on PyBullet and 3/3 on Isaac. With Nav2 in the walled lab it passed 1/1 on Isaac, and 3/3 on PyBullet after the hidden-edge fix; before the fix, three PyBullet tries had failed (one Nav2 abort in the loaded transit, two rejected held fits). The held fit was 0.3-4.7 mm from truth and the place 0.4-6.4 mm from the plan. The 7-10 mm slip did not recur, so the fit was sometimes worse than the plan; the place is now bounded by the camera, not by the slip. [Receipt](evidence/r59-stretch-held-look-2026-12-20/README.md).

December 20 Claude: **The Allegro bench gets a PyBullet grasp with margin (implemented, experimental).** The flatter grasp found on December 19 is now PyBullet's declared Allegro grasp; Isaac keeps the December 10 grasp (`allegro_bench.grasp_stages`). It had failed on Isaac 0/3, so it was not adopted then. Three cycles per backend from the installed module, under the stricter settled-release cycle: PyBullet 3/3 at hold tilt 0.076-0.079 rad (was 0.12-0.14 against the 0.15 limit), Isaac 3/3 at 0.051-0.054. [Receipt](evidence/r58-isaac-self-collision-2026-12-20/README.md#allegro-a-pybullet-grasp-with-margin).

December 20 Claude: **The LEAP hand passes on Isaac with a grasp designed there (implemented, experimental).** The bench cycle now passes 3/3 on Isaac and 3/3 on PyBullet; December 17 was Isaac 2/3, with the thumb roll on its stop every run. The cause was not finger-thumb contact. The December 17 "in the air" probe ran at lift 0, closing on the block, because the lab holds the spawn pose until a lift command. Isaac imports the hand without self-collision: a standalone Isaac probe found no hand-to-hand contact as imported and no thumb motion even with self-collision forced on. On Isaac the three fingers folding to 1.85 drive the block 6-7 mm into the thumb. A screen and full cycles run in the lab on Isaac led to fingers 1.7 with the thumb rolled 0.3: rise 49.8 mm, hold tilt 0.005 rad, shift while closing 1.2 mm, release 0.3-0.5 mm, the thumb where commanded. On PyBullet any thumb roll drops the block, so PyBullet keeps the December 17 grasp, and `leap_bench.grasp_stages(simulator)` declares one grasp per backend. The December 17 and 19 explanations are corrected; their measurements stand. [Receipt](evidence/r58-isaac-self-collision-2026-12-20/README.md).

December 20 Claude: **The Stretch 3 fetch uses its head camera for the block (implemented, experimental).** With `pose_source: rgbd` the Stretch 3 docks, points its head D435i at the pickup table (a new `look` pose solved on the URDF) and plans the grasp from three agreeing RGB-D fits of the block. Truth still picks the table and judges the result. It passed 3/3 on PyBullet and 3/3 on Isaac in `mobile_fetch_lab`, and once on each with Nav2 in `mobile_fetch_lab_walled`, with both interlock probes and withdrawal. The estimate was 0.5-2.2 mm from truth. Placement was 1.4-10.2 mm from the plan: camera mode does not re-measure the block in the jaws, and on PyBullet it sat up to 10 mm off the tool at the place. The runs also found that PyBullet and Isaac render the camera only for subscribers, and the pick node had subscribed for its whole life once a profile had a look pose. That ran every PyBullet Stretch fetch 2.3x slower. The node now subscribes only during a look phase: the camera fetch then took 124 s on PyBullet, and a truth-pose fetch 113.5 s as before. TIAGo also has a look pose and gains the same. [Receipt](evidence/r59-stretch-grasp-2026-12-19/README.md#camera-object-poses-33-pybullet-33-isaac-and-with-nav2-on-each-resultsfetch-rgbd).

December 19 Claude: **The Stretch 3 fetch passes with Nav2 transit in a walled fetch lab (implemented, experimental).** In Navigation mode both drive legs of the Stretch 3 fetch are Nav2 actions with AMCL. The open `mobile_fetch_lab` leaves 513 of 640 lidar beams empty and AMCL drifted 0.3 m, so the new `mobile_fetch_lab_walled` keeps its tables and block inside a 5.2 x 5.6 m room (generated world, grid and MJCF; registry, GUI group and map entries). The fetch passed 3/3 on PyBullet (128-141 s) and 3/3 on Isaac (about 160 s) with both interlock probes; AMCL was 0.010-0.070 m off at handover, the block drifted at most 19 mm in the gripper and was placed within 6 mm of the plan. Two fixes came from the runs: the side-reach Stretch backs off along the table, so its loaded Nav2 leg starts 1.0 m back (`mobile.nav2_back_off`), and the pick node now offers Nav2 only after `lifecycle_manager_navigation` reports active (Isaac had sent the first goal to an inactive navigator, 0/3). The open lab stays unchanged for the TIAGo and F100 evidence. [Receipt](evidence/r59-stretch-grasp-2026-12-19/README.md#nav2-transit-in-a-walled-lab-33-pybullet-33-isaac-resultsfetch-nav2-walled).

December 19 Claude: **The Stretch 3 mobile fetch passes on PyBullet and Isaac (implemented, experimental).** In `mobile_fetch_lab` the URDF Stretch 3 docks parallel to the pickup table with the block in its arm's plane, picks it, folds the telescope in, carries it to the drop table, places it and withdraws: 3/3 on PyBullet (113 s, placed 1.0-1.4 mm from the place point) and 3/3 on Isaac (140 s, 0.3-0.8 mm), with outside `/cmd_vel` during arm motion and arm targets during the carry both refused, plus one fetch from the GUI's pick controls on each. The pick node gained opt-in keys for a side-reaching arm (`arm_mount`, `carry_posture`, `dock_yaw_tolerance`, `fixed_base_maps`); the articulation contract a declared per-coupling tolerance. Isaac needed a 1.8 Nm grip hold during the carry (the 0.005 rad default let the block slide 3 cm) and a 0.01 rad docking heading (1.7 deg is 15 mm at a 0.5 m side reach). The registry now lists Isaac for `mobile_fetch_lab`. The side-reach pick and the GUI checks passed again on this model. Nav2 transit for the fetch remains. [Receipt](evidence/r59-stretch-grasp-2026-12-19/README.md).

December 19 Claude: **The Stretch 3 picks and places on PyBullet and Isaac (implemented, experimental).** The URDF Stretch 3 (`asset_hello_stretch3`) now has gripper Open/Close presets and a measured jaw curve, and a fixed-base side-reach pick and place on the new `stretch_side_reach` map passed 3/3 on PyBullet (placed 3-4 mm from the target) and 3/3 on Isaac (17-19 mm, where Isaac's tool sits about 10 mm from its kinematic estimate), plus one run from the GUI's pick controls on each. Drive, the arm GUI check and the gripper buttons passed again on that model. Fourteen failed runs found what the shared stack needed: planned follower joints for the telescope and second finger, exclusions for overlaps that only appear when the base is welded for planning, a 30 mm route clearance, pacing that respects each joint's rate cap (the 0.1 m/s lift lagged its plan by 0.3 m and swept the fingers into a table), a spawn in the stow posture, and a close to the object's width rather than to the stop (two saturated finger servos pinned the cube 18 mm off-centre on Isaac). The gripper took Menagerie's rubber pads, pitched to lie flat at a 40 mm grasp. New planner options are opt-in; the pacing change leaves every other pick robot unchanged. Nav2 seeds 1-3 on nav_obstacle passed 6/6 on that model (goal B 0.12-0.26 m against the 0.30 m limit; PyBullet seed 1 had failed at 0.35 m on the port model, so goal B keeps a thin margin). A mobile fetch that docks the base in the arm's plane remains: the carry check models the arm's sweep as a circle, which a side-reaching arm beside a table cannot pass without weakening it. [Receipt](evidence/r59-stretch-grasp-2026-12-19/README.md).

December 19 Claude: **Allegro grasp margin - not adopted.** An offline search (243 postures, then 15 placements each) found a grasp that holds the bench block much flatter on PyBullet: 3/3 lab runs at 0.075 rad, against the 0.15 limit (the December grasp holds at 0.12-0.14). On Isaac the same grasp failed 3/3, and so did a variant: the middle finger stops short and the block tips out. The December grasp, 3/3 on both backends, stays. A link-by-link comparison of the collision shapes found Isaac matching the meshes and lying 1-4 mm inside PyBullet's bounds on both the Allegro and the LEAP, so static geometry does not explain the Isaac-only behaviour; the LEAP receipt's explanation is corrected. A grasp designed with Isaac in the loop remains. [Round](evidence/r58-allegro-grasp-margin-2026-12-19/README.md)

December 19 Claude: **The Stretch 3 on PyBullet and Isaac (implemented, experimental).** `asset_hello_stretch3` comes from Hello Robot's official URDF (`stretch_urdf`, Clear BSD), provisioned from a pinned revision. That URDF is written for visualisation: its wheels are box meshes that cannot roll, the base collision touches the floor, the fingers are locked at zero range, and Isaac refuses its unnamed materials. The declared lab changes take Hello Robot's own Menagerie Stretch 3 geometry (cylinder wheels, raised base, frictionless caster, +-0.6 rad fingers). PyBullet also needed true cylinders: its default faceted wheels yawed the base 19 deg over 0.76 m (now an opt-in drive key). Drive (0.2 m/s and 0.5 rad/s caps) and the normal-GUI arm check (lift, 13 mm telescope jog, Home to the stow posture, Stop) pass on both backends. One Nav2 seed on nav_obstacle: Isaac passed (0.084 and 0.141 m); PyBullet reached goal A (0.179 m) but ended 0.35 m from goal B. Grasps, camera tasks and more navigation remain. [Receipt](evidence/r59-stretch-urdf-2026-12-19/README.md)

December 19 Claude: **V13 documented commands and shared experiment manifests (implemented, experimental).** `scripts/check_documented_commands.py` checks every shell command in the README, `docs/*.md` and the tutorials against the source at a revision: packages, launch files and argument names (with includes), executables, scripts and their flags. At `7ae8c978` all 260 checkable commands pass; 147 runtime or environment lines are listed as not checkable. Static only: nothing was run. The GUI **Concurrent experiments** queue now saves and loads the same experiment manifest that `robot-lab-concurrent` runs, and a finished `run.json` or run folder loads as a replay of its recorded command, seed, workload and budgets (the six November 20 gait runs convert into one manifest). Running every documented command and release qualification remain. [Receipt](evidence/v13-commands-manifests-2026-12-19/README.md)

December 19 F100 update. In the [400 Hz experiment](evidence/r143-pro630-f100-2026-11-20/README.md#december-1819-drive-results)
the F100 moved sideways 153 mm, then 143 mm. The loaded run timed out at
closure. The measured delivery still uses the default 1000 Hz setting.

December 19 camera update. The URDF Panda placed [both the arch and octagon](evidence/r57-workcell-rgbd-2026-12-18/README.md)
using RGB-D in all four simulators. The Gazebo octagon was 32 mm off
center but remained upright on the support. The Mobile arm panel reports progress and explains
camera rejections. [Offline replay](../tutorials/urdf-arm-pick-place.md#diagnose-a-camera-rejection)
uses the captured sample without launching a robot.

December 19 TIAGo cylinder. [RGB-D can deliveries](evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-upright-cylinder)
in `mobile_fetch_lab_can` passed through withdrawal in Display and
Navigation on MuJoCo, PyBullet and Isaac. Navigation used Nav2 transit
and direct docking with simulator pose feedback. The Fetch panel now
reports the handoff and peak movement of the object. Isaac had rejected
a rounded wrist target. Planning now uses the controller limits together
with the collision model limits.

December 19 TIAGo correction. The [trace audit](evidence/v6-tiago-park-2026-12-17/README.md)
showed the block tipping over during withdrawal in three Isaac Sim
Display trials. The 99.3 mm GUI lift and the separate motion interlocks
remain measured. Sixteen earlier MuJoCo and PyBullet traces showed the
same fall. The [new camera-guided deliveries](evidence/r57-workcell-rgbd-2026-12-18/README.md#tiago-deliveries)
used a 150 mm open-gripper retreat and stayed upright through the final
base stop in MuJoCo, PyBullet and Isaac Navigation and in Isaac Display.

December 17 F100 update. The experimental **Run fetch** action in Gazebo
Harmonic Display completed pickup, carry, release and clearance in 576.91 s
on `mobile_fetch_lab_f100`. The pads held 1.32 and 1.28 N at lift. The
block rose 42.2 mm and ended stationary inside the support. This gives
the short-block Display task a measured GUI delivery on all four simulators.
Only MuJoCo has a recorded Navigation delivery.
[Gazebo GUI receipt](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-gui-fetch-2026-12-17.json).

December 17 camera update. On the fixed-arm Stepped part map, the URDF
Panda completed camera-guided pick and place in MuJoCo and PyBullet.
Both placed the rigid part upright and stationary on the named support.
[Camera measurements](evidence/r57-stepped-rgbd-2026-12-17/README.md).

December 17 manipulation update. The URDF Panda has now placed both
mesh-foot parts through the normal GUI on all four simulators. Gazebo
Fortress completed three octagonal placements and one arch placement.
Each part was upright, stationary and inside the support after retreat.
The arm relay and pick-and-place node stopped cleanly on the last repeat.
The Gazebo wrapper required SIGTERM.
[Workcell results](evidence/r57-mesh-payload-2026-12-07/README.md#gazebo-fortress).

December 26 release evidence. The support matrix has 682 robot, map, backend
and task cells: 645 passed, 12 mixed, 24 failed and 1 not tested. It now
counts every run of a cell's newest round. The December 9 clean-container run at
`41cd4d97` reproduced the golden comparison and observed Bumperbot missions
on MuJoCo, Gazebo and Isaac. The seven measured tutorials explain each
protocol and its limits. Full release coverage remains open in the roadmap.
[Support matrix](evidence/support-matrix-2026-12-26/README.md) · [Container report](evidence/r91-clean-host-2026-12-09/README.md) · [Comparison tutorials](../tutorials/README.md#measured-comparisons).

December 3 Codex: **R14.3 experimental Gazebo Harmonic Display.** The
normal GUI opened the installed F100 in the short-block workcell. Open and
Close measured 0.9974 and 0.0026 rad, the 54 mm request measured 53.68 mm,
and the owned session exited cleanly. The workcell's manual velocity mux
moved 432 mm forward and 110 mm laterally, below the 150 mm strafe gate.
Independent odometry confirmed the block stayed on its pickup table. The
assisted fixture completed loaded carry and supported release. Workcell pad
feedback and the normal GUI Fetch remain open.
[GUI gripper](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-gui-workcell-gripper-2026-12-03.json) · [Mounted fixture](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-mounted-supported-release-2026-11-28.json).

## November 28 checkpoint

Robot Lab remains partial against the full roadmap. The results below refer
to the maps, robots and simulator versions in their receipts.

| Area | Measured | Remaining |
|---|---|---|
| Ground mobility | Bumperbot and Labbot 16/16 on the four-backend navigation repeat. Bumperbot 10/12 on three more maps (November 28). Four-wheel steering and mecanum 20/20. Car matrix 11/12 in the original round, with the Isaac Ackermann case passing the November 28 rerun. | More maps and seeds, actor maps, and SLAM and 3D SLAM repeats. |
| Legged | A1 and the recovered G1 policy passed 6/6 apiece on the November navigation course. Go2 on MuJoCo and Isaac and one B2 case passed the November 28 tight-goal reruns. | Gazebo Go2 still aborted near goal B. Two other B2 cases missed the 0.30 m end tolerance. BHL walking on terrain and other simulators, and unqualified backends remain open. December 23: Go2 stairs, Go2 Nav2 9/9 and BHL turns are measured (entries above). |
| Aerial | X500 manual GUI flight passed in eight earlier Gazebo worlds and all 12 additional worlds. The moving-walker screen passed 3/3. | Remaining installed worlds, additional flight backends and larger formations. |
| Manipulation | Panda cube 4/4, can 3/3, and stepped part on MuJoCo. Shadow Hand 2/2. TIAGo RGB-D block delivery measured through withdrawal on MuJoCo, PyBullet and Isaac. The F100 completed MuJoCo Display and Navigation and PyBullet and Isaac Display fetches. Stretch completed the full loaded delivery (camera pickup, loaded Nav2 transit, release on the named bench) 3/3 in MuJoCo. | Stretch on other backends and maps, the mounted F100 in Gazebo Harmonic and mounted fetch, more maps and modes, arbitrary mesh payloads, and additional camera-guided backends. |
| Fleet, swarm and marine | Fleet Ward 3/3 and fleet-lift transports 3/3. Gazebo, MuJoCo and PyBullet concurrent Nav2 jobs 6/6. The Isaac coordinator round passed 5/5 jobs with a 1200% CPU budget. USV, AUV and ROV each passed the four-backend 8/8 round. | Open-RMF conflict and lift repeats, larger aerial formations, and broader marine and multi-leg missions. |
| Release | Scoped runtime receipts and the current CI results are available. | Complete matrix, clean-host reproduction, comparison tutorials and optional hardware trials. |

[Detailed implementation and validation queues](../../ROADMAP.md).

November 28 Claude: **V2 three more maps, 10 of 12 (implemented, experimental).** Bumperbot's mission passed nav_warehouse 4/4, small_house 3/4 and simple_office 3/4. simple_office first exposed two faults. PyBullet and Isaac built a world plane as a 1 cm slab centred on the floor; Bumperbot's 5 mm caster touched both faces and was held down at 9.5 kN, so the robot only pivoted. The plane is now a 0.1 m slab whose top face is the floor. The placeholder grid had no free cell; the occupancy generator and reviewer now take several slice heights, and the 0.04 m + 0.3 m grid includes a 5.6 cm floor board that stopped MuJoCo. Gazebo still loses AMCL in the wall-less office, and its small_house final turn did not settle. [Round](evidence/v2-more-maps-2026-11-28/README.md)

November 28 Claude: **Goal B heading for robots whose heading is not scored (implemented, experimental).** The mission aimed goal B along the bearing from the robot, often into the obstacle beside it, where a car or forward-arc footprint does not fit; it now arrives parallel to the obstacle edge when heading is not scored. Rerun of the seven cells that had failed on tight goals: every goal B now plans, and the Isaac Ackermann car, Go2 (MuJoCo, Isaac) and one B2 cell pass; two B2 ends are 0.346 m (limit 0.30) and one Gazebo Go2 goal aborted 0.30 m short. [Round](evidence/v4-tight-goal-heading-2026-11-28/README.md)

November 28 Claude: **V10 a shorter MPPI→Arrival hand-over, measured and reverted.** MPPI parks 0.16 m short and waits out the 30 s progress checker before Arrival finishes (15/15, 74.8 s median). A 20 s allowance gave 14/15 at 60.6 s and 10 s gave 13/15 at 48.7 s: Nav2 Humble's single progress checker also aborts Arrival's slow final approach. The 30 s allowance stays; a per-controller checker remains open. [Round](evidence/v10-mppi-arrival-2026-11-28/README.md)

November 28 Claude: **V7 swarm flocking keeps the group together (implemented, experimental; flocking still not passed).** A member that sees no peer now turns to find the group before driving on, instead of driving straight off. On `nav_empty` the three Bumperbots ended 1.51 and 2.04 m apart (11.1 m before) and stayed within sensing range 92–100 % of the time, but the group's centre moved under 1 m in 120 s: no collective motion yet. [Round](evidence/v7-swarm-flocking-2026-11-28/README.md)

November 28 Claude: **V5 PX4 manual flight in 12 more worlds: 11 passed.** The X500 GUI screen flew the nav, office, warehouse, CELISCA floor 2, residential and stairs worlds (takeoff 2.91–3.10 m, publisher-loss drift ≤ 0.13 m). The takeoff check correctly refused two ground spawns (inside the residential table; beside a stair platform), and those worlds now carry X500 `flight_spawn`s that fly. small_warehouse arms but never lifts from two interior spots; a PX4 physics-step substitution had no effect and was reverted, and the building shell is the open suspect. [Round](evidence/v5-px4-more-worlds-2026-11-28/README.md)

November 28 Claude: **V11 Isaac in the concurrent coordinator: 5 of 5.** The Bumperbot Nav2 workload passed on Isaac alone (0.031 / 0.017 m) and twice beside MuJoCo (MuJoCo kept real-time factor 0.96; Isaac 0.77). The first pass with the 800 % CPU budget stopped every Isaac job (its tree uses about 1000 %), which left MuJoCo passing beside it; Isaac now needs `max_cpu_percent: 1200`. [Round](evidence/v11-isaac-concurrency-2026-11-28/README.md)

November 28 Claude: **V9 harder scan faults force recoveries (implemented, experimental).** On the MuJoCo Bumperbot mission, three seeds each:

- A 1 s scan delay passed 3/3. Two runs needed recoveries, which cost 8–9 s at resume A.
- 10 % near-range outliers passed 2/3. Seed 3 aborted after 28 collision stops.
- Ranges 0.6 m short for 30 s passed 0/3. Every resume A aborted during the fault (start in lethal space, collision stops). Goal B then passed twice after the fault ended.
- Clean runs passed 3/3.

[Round](evidence/v9-harder-faults-2026-11-28/README.md)

November 28 Claude: **V7 flocking travels (implemented, experimental).** A `migrate` swarm option steers flocking members toward a shared heading, using their measured world heading, but only in the straight-on states where a member sees its peers. Three Bumperbots in Gazebo `nav_empty` moved 6.19 and 6.38 m in 120 s, with all pairs within sensing range 85 and 100 % of the time; before, they moved under 1 m. Migrating while searching for lost peers too scattered the group (33–53 %) and was reverted. [Round](evidence/v7-swarm-flocking-2026-11-28/README.md#migration)

November 28 Claude: **V1 vacuum 15 of 15 after two oomwoo contact fixes (implemented, experimental).** A contact dump located the MuJoCo office rooms freeze. The casters reached the wheels' contact plane, so MuJoCo carried the 9.75 kg robot on them (~96 N) while the drive wheels had 0-9 N. Along the kitchen window wall, the full-friction rim pressed in at 25-30 N and lifted a drive wheel, which is why every freeze happened at x = 9.13. The casters now stop 2 mm above the wheel plane, and the body and bumper slide at mu 0.2. All three jobs then passed on Gazebo, MuJoCo (twice), PyBullet and Isaac, docked within 0.064 m and 4.3°. [Round](evidence/v1-vacuum-caster-shell-2026-11-28/README.md) *Correction, December 23: the robot weighs 3.58 kg; the 9.75 kg came from MuJoCo's import inventing a base mass. The jobs passed again at 3.58 kg.*

December 7 Claude: **V9 driving on generated terrain (implemented, experimental).** New `scripts/terrain_drive_probe.py` drives a robot straight from `generated_hills`' spawn pad at 0.3 m/s for 8 m on four headings (grades up to 35°) and compares truth with the generated surface: progress, height, pitch and roll against the grade, and wheel slip, with a 5 m flat baseline on `nav_empty`. The Ackermann car reached 16/16 on Gazebo, MuJoCo, PyBullet and Isaac with matching contact: 0.27–0.30 m/s, pitch against grade 0.9–3.2° RMS, height within 8 mm RMS. `lab_tracked` reached 11/12 on its three backends; MuJoCo slid sideways off the 35° line. Bumperbot (4/16) and Labbot (6/16) drive 5 m flat on every backend but stall on the hills with their wheels spinning. Their diamond stance has casters at the wheels' contact plane, and from 1.6–2.7 m out the terrain repeatedly puts the casters above the drive wheels and unloads them. Isaac stopped at the first such stretch in 5 of 8 drives, and MuJoCo and PyBullet carried them further, so their terrain results are not comparable across backends. Not confirmed by a raised-caster variant. [Round](evidence/v9-terrain-drive-2026-12-07/README.md)

December 7 Claude: **V9 walking on generated terrain (implemented, experimental).** The same 8 m lines with the legged policy robots in `mode:=slam`: A1 8/8 (MuJoCo, Isaac), Go2 12/12 (MuJoCo, Isaac, Gazebo), G1 7/8 (it fell once on Isaac on the 35° line), with trunk height and speed at their flat-ground levels. The first round reached 9/24 because every backend lifted the robot clear of z=0 only, and on the 0.95 m spawn pad a trunk-rooted robot started with its feet inside the hill. Generated maps now record `spawn.ground_z`, and the launch clears the rest pose above it (`spawn_ground_z`, `auto` from the map). [Round](evidence/v9-terrain-walk-2026-12-07/README.md)

December 7 Claude: **V9 flight over generated terrain (implemented, experimental).** New `scripts/terrain_flight_probe.py` runs Flight mode from a terrain's spawn pad: the takeoff check, a planned route, and a landing on the hillside, with truth compared against the surface. On `generated_hills` the drone passed 8/8 on Gazebo (X500) and MuJoCo (Iris), landing on 5–16° slopes. Over a ridge of the new `generated_flight_ridges` it passed 7/8, after a planner fix: the aerial planner measured heightmaps with 7 ms trimesh queries, and one route over the ridge took 550 s against its 25 s budget. Heightmaps are now measured on their own grid (exact near the surface, a lower bound above), and the plans take 11–19 s. The miss was the MuJoCo Iris, which touched down on an 18° slope and rolled over while PX4 reported it landed. The drone now spawns on the terrain's pad. [Round](evidence/v9-terrain-flight-2026-12-07/README.md)

December 7 Claude: **R5.7 mesh payloads in the GUI (implemented, experimental).** The MJCF generator now splits a concave loose-body mesh into CoACD convex parts, since MuJoCo would otherwise collide its convex hull. The spawner no longer caps loose-body mesh hulls at 4 vertices, which had turned payloads into tetrahedra. The URDF Panda's normal MuJoCo GUI pick and place passed 3/3 for a convex octagonal foot (`arm_pick_place_compound_mesh`) and 3/3 for a concave arch foot (`arm_pick_place_compound_arch`), placing each part within 2.8 mm, upright and stationary. The first convex runs, made with the capped hull, are kept as superseded. PyBullet and Isaac now build the same mesh parts, and both parts passed 3/3 on each. Before that, its static world had kept a copy of each payload's mesh, and the part rested on its own copy. [Receipt](evidence/r57-mesh-payload-2026-12-07/README.md)

December 7 Claude: **R10.7 tracks on Isaac (implemented, experimental).** Fixed-flipper `lab_tracked` now runs on Isaac with the same contact-force track law as MuJoCo and PyBullet. Its belt colliders are frictionless and get PhysX contact reports, and the law's force is applied at each contact. It turns in place within 0.005 rad of its odometry, reaches the `nav_obstacle` Nav2 goal 2/2, maps the world, stops on operator loss and crosses `generated_hills` 4/4. A first port driven by PhysX surface velocity wandered 0.2–0.6 m in turns; it is kept, together with a run where the frictionless material, authored after the simulation had started, never reached PhysX. The articulated-flipper variants also run on Isaac, with flipper servos as PhysX position drives that hold within 0.007 rad on flat ground. They do not climb the 0.18 m step: the rear flippers are back-driven at the riser and the hull rears to 1.05 rad. [Receipt](evidence/r107-isaac-tracks-2026-12-07/README.md)

December 7 Claude: **V7 snake approach floor (implemented, experimental).** Nav2's approach speed floor for serpentine robots is now 0.025 m/s instead of 0.005 m/s; at 0.005 m/s the snake barely moved and dithered near its goal. The MuJoCo saved-map goal passed 2/3 (was 1/3), ending 0.125–0.138 m from the goal within the 0.15 m contract. The remaining run shuffled forward and back at Reeds–Shepp cusps for 400 s. [Round](evidence/v7-snake-approach-2026-12-07/README.md)

December 7 Claude: **V5 PX4 flight on PyBullet (implemented, experimental).** `px4_iris` now flies on PyBullet (`simulator:=pybullet`), using the MuJoCo plant's vehicle, sensors and PX4 lockstep on Bullet physics over the map's SDF collision world. It passed 11/11: the `aerial_course` route 3/3, `generated_hills` 4/4 and routes over the ridge 4/4. The first round lost one landing because Bullet multiplies friction coefficients (0.5 × 0.5), so an Iris slid down a 12° slope and rolled over; the plant now uses friction 1 like MuJoCo and Gazebo. [Round](evidence/v5-pybullet-flight-2026-12-07/README.md)

December 7 Claude: **V7 Open-RMF lift repeats (measured).** MOLAR's lift round trip through the Open-RMF patrol interface (`fleet_facility` L0 → L1 → L0, Gazebo) passed 3/3. Every arrival was settled within 0.075 m of its exit target, on the right floor map, as in the single November 20 run. [Round](evidence/v7-rmf-lift-2026-12-07/README.md)

December 7 Claude: **I17 loaded MOLAR lift ride (measured).** MOLAR carried a loose 0.5 kg box through the Open-RMF lift round trip 3/3. The box stayed on the deck in every sample, rose 3.00 m and drifted at most 8.6 mm, and the arrivals were within 0.077 m. Only loaded boarding had been measured before. [Round](evidence/v7-molar-loaded-lift-2026-12-07/README.md) The cargo-loss response passed 3/3 too: with the box moved off the deck while MOLAR drove, the fleet latched its cargo fault within 0.9 s and stopped the robot within 1.2 s, after at most 0.07 m of travel. [Round](evidence/v7-molar-cargo-loss-2026-12-07/README.md) With a parked Bumperbot peer in the same RMF fleet, MOLAR's lift round trip passed 2/2 and the peer stayed in place. [Round](evidence/v7-molar-fleet-peer-2026-12-07/README.md)

December 7 Claude: **V2 SLAM and 3D SLAM (measured).** Bumperbot mapped `nav_obstacle` and `nav_maze` with slam_toolbox on all four backends (8/8), with trajectory RMSE 0.013–0.061 m and 93–100 % of mapped walls within 0.10 m of the reference. It mapped `nav_obstacle` with RTAB-Map 3D SLAM on MuJoCo and Gazebo (2/2, 0.03 m). [Round](evidence/v2-slam-2026-12-07/README.md)

December 9 Claude: **I3 BlueROV2 licence resolved and the ROV qualified on Gazebo (implemented, experimental).** The BlueROV2 Heavy's source package declares MIT but ships no licence file. Its model's author publishes the same hull and propeller meshes under MIT with licence files, and the vertex positions are identical. Provisioning now takes the meshes from there, after checking the geometry matches and the licence text is present. The vehicle then passed the lab ROV probe with strafe and descent added, 3/3 on Gazebo (surge 1.23 m, yaw 1.20 rad, strafe 0.78 m, descent 0.62 m, disarm on operator loss). The current input does not act on its source hydrodynamics, so current response is not qualified. [Round](evidence/v7-bluerov2-2026-12-09/README.md)

December 9 Claude: **V13 clean-host reproduction at the current revision (measured).** `scripts/clean_host_reproduction.sh` rebuilt `41cd4d97` from scratch in a fresh ROS 2 Humble container, with dependencies from the package manifests only. All 25 packages built, the fast test tier passed (1535 passed), the Bumperbot Nav2 mission passed on MuJoCo, Gazebo and Isaac inside the container, and all 25 golden-comparison accuracy figures matched the host exactly. The last such run was 591 commits earlier, on October 19. [Round](evidence/r91-clean-host-2026-12-09/README.md)

December 9 Claude: **V6 TIAGo caster friction on Isaac (measured; no change adopted).** The parked Isaac TIAGo creeps because its fixed caster spheres carry the source friction of 0.01. A sweep raised only the casters' Isaac friction. 0.05 cut the parked drift from 60 mm to 1.1 mm in 120 s, but it also halved forward travel (0.277 to 0.148 m in 6 s) and cut in-place turning from 0.60 to 0.07 rad; at 0.1 and above the base does not move. No value kept driving unchanged, so TIAGo keeps the source friction, and its installed model is byte-identical to before the sweep. [Sweep](evidence/v6-tiago-caster-2026-12-09/README.md)

December 9 Claude: **R11 MOLAR safety scanners from the manufacturer's description (implemented, experimental).** MOLAR and the bare ProBOT L now scan at the heights in ASTI's technical description: the front scanner at 12 cm and the fitted reverse scanner at 8 cm. The reverse scanner publishes `/scan_rear` in Gazebo over the ±60° of its 170° that the simulated hull does not block, and both Nav2 costmaps use it. The CELISCA Nav2 mission passed 3/3 and the Bumperbot regression passed. Goal errors were somewhat larger than on December 6 (mean 0.150 against 0.085 m), mostly in localization, which three runs cannot attribute. Identified dynamics still need logs from the real robot; the simulated speed and acceleration sit inside the published specification. [Round](evidence/r11-molar-sensors-2026-12-09/README.md)

December 9 Claude: **V10 cross-track bisect (measured; inconclusive).** The 0.44 cm cross-track rise between the October and November Gazebo control rounds was bisected in a separate test clone, building each revision and repeating the 30-trial round. The good end itself now measures +0.125 cm, so part of the rise is the host. Revisions up to November 2 average +0.12 cm and later ones +0.35 cm. The commit the bisect named only touches fleet code the run never loads, and its step is within noise (0.17 ± 0.15 cm). Resolving one commit would need about four times the trials per step. [Bisect](evidence/v10-bisect-2026-12-09/README.md)

December 10 Claude: **V12 joystick trial kit (ready; needs a gamepad).** The physical joystick trial needs a person and a gamepad; this host has neither (its only joystick device is the touch panel, and it cannot emulate one). A recorder now times each operator event (enable, neutral, unplug, Space, window close) to the command reaching zero and the base stopping by truth. An eight-step checklist guides the operator. A dry run with a script standing in for the GUI stopped the base 0.33 s after the unplug event. **Corrected December 17:** the ROS `joy_node` path opens SDL index 0, not `js0`, and SDL lists no device here (the touch panel is excluded), so a gamepad plugged in also reaches the deadman path. GUI Space does not override a held deadman (mux priority 99 over the GUI's 90); step 8 records it. [Kit](evidence/v12-joystick-trial/README.md)

December 18 Claude: **V4 legged navigation on generated terrain (implemented, experimental).** (Correction, December 25: the navigation map was mirrored north-south in this round; see the [repeat](evidence/v4-terrain-nav-moe-2026-12-25/README.md).) On open hills a 2D lidar only sees the ground: AMCL matched hillsides against a map of steep slopes and drifted (a Go2 ended 1.9 m from a goal it believed it had reached). The new `terrain_localization` node locates the robot by matching each scan's ground hits to the terrain's known surface - from the true pose, raw hits lie within 3 mm of it - and owns `map -> odom`; it also republishes `/scan` without ground returns, so the costmaps see only real obstacles. Gazebo's GPU lidar beams point 0.40 deg below the scan plane (fitted; corrected). Leg odometry now judges stance from the plane of the feet: on slopes the old gravity rule ignored the uphill feet and read 0.44-0.71 of the distance. Quadrupeds navigate on `generated_hills_legged` (the same terrain with slopes blocked above 25 deg): Go2 7/9 across Isaac, MuJoCo and Gazebo, A1 5/6; the G1 1/6 (it fell twice, and on Isaac its scanner sees almost no ground) and the B2 0/3 (no path to goals beside blocked patches). Flat `nav_obstacle` 4/4. After the round the localizer republishes its correction at 10 Hz; a rerun of the G1 MuJoCo cell that lost map -> odom ran without transform errors but still ended 0.49 m from goal A on odometry alone. [Round](evidence/v4-terrain-nav-2026-12-18/README.md)

December 17 Claude: **R5.8 the LEAP hand on PyBullet and Isaac (implemented, experimental).** The open-source LEAP right hand (dex-urdf, MIT) is the second URDF hand on the lab bench, on the Allegro's bench, lift and articulation interface, now shared (`hand_bench`; the refactor reproduces the Allegro install byte for byte). Its finger servos keep the source 0.95 N·m. It grasps a 40 mm, 100 g box (the thumb-to-finger gap is about 48 mm), lifts it 5 cm, holds it 3 s, sets it down and releases it: PyBullet 3/3 and Isaac 2/3, judged by truth, with a stricter release check that also waits 3 s. The grasp closes the thumb, then the fingers; the release opens the fingers while holding the thumb at its measured angle, after a still-squeezing thumb pushed the released block 5 mm on Isaac. On Isaac the folding fingers press on the thumb in every run, even in the air, forcing its roll to its source limit; in one run it crossed the bound and the articulation safety fault stopped the lift. PyBullet, where the grasp was designed, does not reproduce that contact, and lower index targets lose the hold. [Round](evidence/r58-leap-urdf-2026-12-17/README.md)

December 10 Claude: **R5.8 the Allegro hand on PyBullet and Isaac (implemented, experimental).** Until now every lab hand ran on MuJoCo only. The Wonik Allegro now also runs from an open-source URDF (dex-urdf), mounted palm down on a lab bench lift and driven through the same articulation interface as TIAGo's arm. It grasps a 100 g box from a post, lifts it 5 cm, holds it 3 s, sets it down and releases it: PyBullet 3/3 and Isaac 3/3, judged by simulator truth. Its finger servos use the published 0.7 N·m joint torque. The grasp closes the fingers before the thumb; closing everything at once let the thumb shove the box aside on Isaac. Isaac also now starts joints whose range excludes zero at their home position, which fixes the Kinova arm's start there too. The grasp tolerates only a few millimetres of placement error, and the other hands and the Stretch are not ported. [Round](evidence/r58-allegro-urdf-2026-12-10/README.md)

December 8 Claude: **V7 the snake reaches its saved-map goal 3/3 (implemented, experimental).** The snake's trouble near goals came from its map, not its control. Every saved snake map had been registered to the world 0.28–0.31 rad off. The relay rotated the snake's scan by moving its start angle on every message, and slam_toolbox fixes a laser's angles from the first scan, so it read later scans with stale angles. AMCL reads the angles per scan, so it slowly turned to the true heading, away from a goal converted with the wrong registration. The relay now keeps a fixed angle grid and shifts the beams. The snake's turning was also measured for the first time: 2.1–2.4 m radius at half the commanded yaw rate. A doubled yaw bias makes it follow the command at a 1.1 m radius, and the planner now uses 1.2 m. On MuJoCo the saved-map goal then passed 3/3, 0.036–0.070 m from the goal in about 55 s of simulation (December 7: 2/3, 0.125–0.138 m). On PyBullet the snake now maps, and after its rolling odometry was repaired it reached the saved-map goal 2/2 for the first time (0.142 and 0.150 m, near the 0.15 m limit). On rigid contacts only about 4 of its 20 wheels carry it, lightly loaded wheels spin freely or barely turn, and each joint sample had been paired with the previous gyro sample. A short wheel-support hold, a wheel-load Arm rule, dropping up to two disagreeing wheels, matching gyro samples by time and weighting each wheel by its load fixed most of that. PyBullet odometry still measures only 69–80 % of the distance, because the wheels skid. MuJoCo passed 2/2 again with all of it. [Round](evidence/v7-snake-radius-2026-12-08/README.md)

December 8 Claude: **V3 four-wheel steering and mecanum on more maps (measured).** The four-wheel-steering car in its four patterns (Ackermann, in-phase, crab, pivot) and the mecanum car ran the November 21 mission on `nav_warehouse` (seed 1), new for them, and on `nav_obstacle` with seed 2, on Gazebo, MuJoCo, PyBullet and Isaac: 40 of 40 passed, every goal within 0.228 m and 4.3° by truth. The runtime evidence index now holds 914 records and the support matrix 386 measured cells. [Round](evidence/v3-4ws-maps-2026-12-08/README.md)

December 8 Claude: **V5 a car and a crowd cross the drone's route (implemented, experimental).** In the new world `aerial_moving_traffic`, a 4.2 m car crosses at 4 m/s and a group of five people at 1 m/s, moved by the flight probe (`--traffic`). The drone's tracker now counts a cluster up to 3 m wide as moving when the ends of it that are not cut by the camera's view move, so a car is no longer always dismissed as scenery. Each moving track also marks its line of observed travel 8 m beyond where it was seen, for the walkway hold. The RGB-D X500 flight passed 3/3 in the final configuration, with people no closer than 1.72 m and the car 1.95 m, then the sensor-loss landing. Two rounds are kept as superseded. In the first, the group turned back out of the camera's view and the drone passed 0.25 m from a person, which led to the walkway lines. In the second, the 30 m field's edge left the high camera without valid depth near the goal, so the field is now 50 m. The car is still recognized as moving only in brief moments, mostly because the drone sees it near the 8 m depth limit, where a crossing car cannot be told from scenery. [Round](evidence/v5-traffic-2026-12-08/README.md)

December 8 Claude: **R10.6 multi-leg saved-map goals on Isaac, and a Gazebo start-pose fix (implemented, experimental).** The gait launch now runs Isaac physics at 250 Hz instead of 1000 Hz. Isaac applies the leg PD as implicit drives, so the larger step stays stable, and the multi-leg robots run at 0.13–0.18× real time instead of 0.05×. The hexapod, octopod and centipede then reached their saved-map goals on Isaac 6/6 over two rounds (0.052–0.138 m); before, none had passed there. On Gazebo the December 6 initial-pose node started AMCL 90° off, because the hexapod's odometry starts at −90°, and Nav2 reported a goal 0.94 m away by truth as reached. The node now applies only the odometry's motion since it first saw it, and the Gazebo hexapod passed 2/3 (0.061 and 0.147 m). In the third run AMCL's estimate jumped 1.2 m while the hexapod turned near its goal, and Nav2 steered from the wrong pose. Three more runs, now recording the filtered lidar scan, passed 3/3 (5/6 in all): the lidar sees the legs, but the self-filter removes every such return, so the jump's cause stays unknown. [Round](evidence/r106-gait-isaac-rate-2026-12-08/README.md)

December 8 Claude: **R10.7 Isaac tracked vehicle climbs every stair course (implemented, experimental).** With the flipper joints' velocity bound fixed, the earlier flipper joint-rate term in the Isaac track law turned out to kick the hull's yaw at each riser. That drift sideways was what made the flight and up-and-over stop in the flipper policy's hold. Without the term, Isaac climbs all five steps of the flight (ledge stop at x 2.58, MuJoCo 2.53) and goes up and over in 92.6–92.7 s (MuJoCo 92.8 s), with roll below 0.07 rad. The automatic step is crossed 6 of 6 since the velocity fix, fixed flippers stop at 0.664 rad as on MuJoCo, and the flat probe and Nav2 goal still pass. [Round](evidence/r107-isaac-flipper-step-2026-12-07/README.md)

December 8 Claude: **R10.7 amphibious rover on Isaac (implemented, experimental).** `lab_amphibious` now runs on Isaac through the normal marine launch. The Isaac runtime applies the same water forces as MuJoCo and PyBullet (buoyancy per collision cell, immersion-gated propellers, hull drag) and runs the wheel servos and suspension springs as implicit PhysX drives with the same gains and caps. The shore round trip (bank, water, bank) passed 3/3 within 0.10 m of both goals, at the Gazebo heights, so the rover runs on all four backends. Three fixes on the way are kept as superseded runs: explicit efforts needed 500 Hz physics (0.1× real time), the visual-only water plane was a solid lid, and the marine route's 180 s budget counted wall time, so it now counts simulated time. [Round](evidence/r107-amphibious-isaac-2026-12-08/README.md)

December 8 Claude: **V9 walker shove repeated (measured).** Two more runs per backend of the December 6 case (a walker shoves a parked Bumperbot) gave exactly the same push as before on every backend: Gazebo 0.461 m, MuJoCo 1.231 m, PyBullet 1.532 m, Isaac 1.300 m. The spread is each engine's model of the person (pose-commanded body on Gazebo, kinematic or mocap elsewhere) and friction pair, not noise. It was not tuned toward one backend, because no physical reference exists. [Round](evidence/v9-actor-push-repeats-2026-12-08/README.md)

December 8 Claude: **R10.7 Isaac tracked step crossed 3/3 (implemented, experimental).** Isaac's URDF importer had turned the flipper servos' 0.3 rad/s rating into a hard PhysX joint velocity bound (17.19 deg/s), and under riser load that bound let the flippers be back-driven at up to 2.9 rad/s while the drive delivered a median 6 Nm. The ROS side already slews flipper targets at 0.3 rad/s, so the Isaac runtime now gives flipper joints a 20 rad/s bound. The strong-flipper vehicle then crossed the 0.18 m step 3/3 (tilt 0.31–0.35 rad, previously 4/8 with up to 1.57 rad), and no flipper fell 0.5 rad behind its target. The five-step flight and up-and-over courses stayed upright but stopped in the flipper policy's hold. The flat probe and Nav2 goal are unchanged. [Round](evidence/r107-isaac-flipper-step-2026-12-07/README.md)

December 8 Claude: **R10.7 Isaac flipper drive under load (measured).** A new per-step log while a flipper is over 0.5 rad from its target shows that on the riser the articulation holds the commanded −0.8 rad target, yet the drive delivers a median 6 Nm (at most 25 Nm) where its kp 80 law asks for the 40 Nm cap. The back-driven joints move at up to 2.9 rad/s against their 0.3 rad/s URDF maximum velocity, which is the next thing to check. The auto step crossed 2 of 3 in this round, 4 of 8 on Isaac with the two fixes. [Round](evidence/r107-isaac-flipper-step-2026-12-07/README.md)

December 8 Claude: **R10.7 flipper servo bench (measured).** On flat ground the strong-flipper servos behave the same on Isaac and MuJoCo: lifting targets are reached within 0.002 rad, both stop pressing down at the same 0.690 rad floor contact, and Isaac reports 7.3–8.1 Nm there, as the kp 80 servo law predicts. The 2–7 Nm read at a 1.3 rad error in the failed Isaac step runs is therefore specific to the loaded riser; a per-step log of the drive there is next. [Bench](evidence/r107-flipper-servo-bench-2026-12-08/README.md)

December 8 Claude: **V7 two robots taking the lift in turn: passed 3/3 (implemented, experimental).** The December 7 deadlock (the waiting robot parked in the single landing lane the passenger must leave by) is fixed without changing the facility layout. A new landing gate in the fleet controller lets no member enter a landing zone while another holds the car or a landing. The RMF adapter now counts leading path waypoints within 0.2 m of the robot as reached: a replanned path had sent MOLAR back to the landing vertex just behind it, and the half turn stopped against the lift wall. With both, MOLAR and a Bumperbot rode up and back in turn 3/3 (582–590 s, never both in the car, 2.35 m apart at closest). MOLAR's solo lift trip still passes. Intermediate rounds (1/3 with the gate, 2/3 with a first-waypoint-only skip) are kept. [Round](evidence/v7-lift-turns-2026-12-07/README.md)

December 8 Claude: **V5 people who react to the drone (measured).** In the new world `aerial_moving_reactive` the two people are models the flight probe moves through Gazebo's `set_pose` service: walker 0 stops while the drone is within 3 m, and walker 1 turns back. The RGB-D X500 moving-walker flight passed 3/3, with reactions in every run (all during the 3.5 m walkway overflights), walkers no closer than 1.73 m, and the sensor-loss landing in about 18 s. Three superseded rounds are kept: an XML comment with `--` broke the world, a protobuf version clash killed the walker thread, and a 2.6 m reaction ceiling sat below the overflight. [Round](evidence/v5-reacting-people-2026-12-08/README.md)

December 8 Claude: **V5 PX4 flight on Isaac Sim (implemented, experimental).** PX4 v1.16.2 SITL now flies the Iris on Isaac Sim physics as well: a Kit-side server (`robot_lab_isaac/px4_isaac_server.py`) steps one rigid body in the map's Isaac geometry, and the plant (`px4_isaac_plant.py`) keeps the MuJoCo plant's rotors, sensors, GPS and lockstep. The course route passed 3/3, `generated_hills` 4/4 and the low ridge routes 4/4, with every landing upright (up to a 16.2° slope). PX4 now flies on all four backends. A first round stopped at launch because its edit check matched an unrelated line; it is kept as superseded. [Round](evidence/v5-isaac-flight-2026-12-08/README.md)

December 8 Claude: **R10.7 Isaac tracks: a traction leak tried and removed.** Decaying the track law's traction integral while both belts are commanded still did not change the outcome: the strong-flipper step was crossed 1 of 3 (1 of 2 without it), and the flight and up-and-over cases swapped which one rolled over. The patch is kept with the evidence. The runs part at the rear flippers instead: in the failed runs they were back-driven past zero to +0.5 rad against a −0.8 rad target while their measured effort read only 2–7 Nm, so the Isaac flipper servo is the next check. [Round](evidence/r107-isaac-flipper-step-2026-12-07/README.md)

December 8 Claude: **V6 TIAGo fetch on Isaac: not passed (0/2).** With Codex's symmetric jaw coupling the jaws closed evenly on the block in both runs. During the close, though, the parked base crept forward at about 0.7 mm/s and dragged the gripped block along the table, so the wrist ended 0.024 rad off its target and the close stage timed out. A parked-base probe then showed the creep without the arm: with no command at all, the parked TIAGo drifts 59–60 mm in 120 s on Isaac and does not move on MuJoCo, and its wheels roll (0.35 and 0.96 rad), so the base is not held. A wheel log then showed the applied wheel target is exactly zero and the live drives are as authored (kd 5.7e5 Nm s/rad, 6 Nm cap), yet the parked wheels jitter at up to 0.81 rad/s while reporting a median 0.15 Nm. The drift varies 2–64 mm per run. Bounding the wheel damping to 120 Nm s/rad changed nothing (63–64 mm; fetch 0/2, one run reached the lift) and was removed, and removing the source wheel losses changed nothing either. The cause is the source's 0.01 friction on the fixed caster spheres: with the floor's default caster friction the parked base holds (0.0 mm). That value belongs to the hash-checked source contract, so the Isaac caster model is left for the asset owner to choose. [Round](evidence/v6-isaac-tiago-fetch-2026-12-08/README.md)

December 8 Claude: **P4 MuJoCo large-world speed: the remaining options measured, none adopted.** MuJoCo's step grows by 0.047 ms per 1,000 static collision-flex elements and does not skip rigid world flexes, which is what holds celisca_floor_1 at RTF 0.81–0.83. Only a quarter of its 70,029 collision faces are coplanar, so turning flat regions into convex geoms cannot reach real time. Quadric simplification removes whole small parts even at 30 % (surface 3.2 m from the result). Reaching RTF 1 there needs an engine-side change. [Measurement](evidence/p4-collision-reduction-2026-12-08/README.md)

December 7 Claude: **V7 two robots taking the lift in turn: not passed (0/3).** A new probe sends MOLAR up the Open-RMF lift, then sends it down at the same moment as a Bumperbot is sent up, then brings the Bumperbot back. The lift was never shared, but every run deadlocked at a landing: `fleet_facility` has one landing lane per floor for both boarding and leaving, and RMF parks the waiting robot in it, so the passenger in the car cannot get out. The fix needs a waiting spot off the exit lane and a re-run of MOLAR's lift trips, and was left for later. A first run with `rgbd: false` also froze the Bumperbot through the known lidar fault. [Round](evidence/v7-lift-turns-2026-12-07/README.md)

December 7 Claude: **R10.7 Isaac tracks: the stopped hull kept rearing; two fixes (implemented, experimental).** At the 0.18 m step with fixed flippers, Isaac and MuJoCo reared identically up to the 0.6 rad tilt stop. After it, Isaac kept rearing to 1.26 rad with a zero command. The new track log showed why: the jitter in PhysX's reported angular rate, read through the contact lever arms, became one-sided slip, and the law's traction integral wound up to a 150–190 N push. The Isaac law now takes the angular rate from the pose change, so the stopped hull holds at 0.66 rad as on MuJoCo and Gazebo. Flipper contacts now also move at the flipper's joint rate. The strong-flipper automatic step was crossed on Isaac for the first time (1 of 2), and the flight reached its second step, but the up-and-over course rolled the vehicle. The flat probe and the Nav2 goal are unchanged. [Round](evidence/r107-isaac-flipper-step-2026-12-07/README.md)

December 7 Claude: **V4 walking and turning screens, and a yaw-rate trim (implemented, experimental).** A new screen (`scripts/legged_motion_screen.py`) drives each legged policy robot forward, in place and on an arc on flat ground and judges each phase against its command by truth. Only G1 passed at first. A1 turned at 0.10–0.33 of a 0.5 rad/s command but 0.86–0.89 of 1.0 rad/s, so its policy under-responds to small yaw commands. The legged policy controller now trims the yaw command it hands the policy with integral feedback from the measured yaw rate, held within the command limit. With it A1 turns at 0.98 on MuJoCo and Isaac, and arc headings reach 0.96–1.02 on every backend. B2 passes on Isaac at its 0.5 m/s floor. Go2 still cannot turn on the spot, a known limit of its policy, and B2's MuJoCo forward speed stays at 0.69 of the command. The legged Nav2 mission passed 18/18 with the trim on. [Round](evidence/v4-legged-motion-2026-12-07/README.md)

December 7 Claude: **R13.3 vacuum sock false positives were part boxes (implemented, experimental).** On the three held-out sets, every false positive of the installed detector at 0.75 overlaps a real object of its class (IoU 0.1–0.5); none is a phantom or a class confusion. 18 of 24 sock false positives are a second box on a sock already matched. The loader now drops a sock, shoe or pet-waste box at least 60 % inside a stronger box of its class: sock false positives 6 → 1 and 17 → 6 at one lost sock, pet waste 3 → 0. Cables are exempt, because a cable's part box marks its far end; with it suppressed the robot drove onto a cable. The learned small_house mission passes 2/2 with the rule and 1/1 without at the current revision. [Round](evidence/r133-part-boxes-2026-12-07/README.md)

December 7 Claude: **V3 car seeds and the warehouse (measured).** The Ackermann, rear-steer and anti-Ackermann cars ran their mission on all four backends with `nav_obstacle` seeds 2 and 3 and `nav_warehouse` seed 1: 35/36. The MuJoCo rear-steer warehouse cell failed three times. Its seeded goal B lies behind a 0.6 m gap beside a pallet. The goal selector counts that gap passable only through floating-point rounding, and the car's footprint check refuses it. The selector stays unchanged so that recorded seeded goals do not move. Indexed; the support matrix now has 366 measured cells. [Round](evidence/v3-car-seeds-2026-12-07/README.md)

December 7 Claude: **V2 seeds (measured).** The navigation matrix ran with seeds 2 and 3 for Bumperbot and Labbot on all four backends and both maps, and passed 32/32. Every cell has now passed three seeds. The runs are indexed, and the support matrix was regenerated (354 measured cells). [Round](evidence/v2-nav-seeds-2026-12-07/README.md)

December 6 Claude: **V9 relocalization on two more maps; corrections carried to their time (implemented, experimental, opt-in).** Under the 0.1 rad/s gyro bias, Bumperbot's mission on `nav_maze` and `small_house` (MuJoCo and PyBullet, seeds 1–3) passed 11/12 with `localization_relocalize:=true` against 3/12 without, and clean runs passed 12/12 with no attempt. No correction picked a wrong place in the maze's repeating corridors. The failure was a good −11.5° correction made during a recovery spin. AMCL's odometry lookup at the scan's stamp failed, which every relocalization run logged, so it applied the pose at its next update 1.2 s later without the 29° turned in between, and the estimate went 43.5° off. The health node now carries an accepted pose along odometry to the newest transform and stamps it there, and it searches only while turning slower than 0.4 rad/s. The same 12 runs then passed 12/12, clean runs 4/4, and no step left the estimate more than 0.16 m off. [Round](evidence/v9-relocalize-maps-2026-12-06/README.md)

December 6 Claude: **V2 a stalled Isaac runtime is reported (implemented, experimental).** Twice in 387 recorded Isaac launches the runtime reported ready and then never stepped; the mission waited 600 s for localization with no error. The spawner's health (`/robot_lab/health`) now turns ERROR, and its log says so, once a ready runtime has sent no physics state for 30 s. A first live check froze Kit with SIGSTOP for 40 s, and the error appeared only on resume: drive writes to the frozen runtime's stdin had filled the pipe and blocked the spawner's executor. Runtime commands now go through a bounded outbox and a writer thread, dropping periodic drive targets when full. The same freeze was reported 31 s in, and the Isaac `nav_obstacle` mission still passes. The hang's cause is open, and the session must be restarted. [Check](evidence/v2-isaac-stall-2026-12-06/README.md)

December 6 Claude: **V10 MPPI alone re-run; a goal latch does not help it.** After the RPP fix the same day, the question was whether Humble's per-replan goal-checker reset also explained MPPI's October 7/15 without the Arrival fallback. It did not. On the R7.7 protocol (Gazebo `nav_maze`, five seeds, 0.07 m / 0.03 rad), MPPI alone passed 10/15 and parked 0.07–0.18 m from every failed goal by estimate, with zero commands, never inside the checker's tolerance. Inside a new generic latching wrapper (`robot_lab_controller::GoalLatching`, opt-in `mppi_goal_latch:=true`) it passed 8/15. The wrapper stays off, and the Arrival fallback remains how MPPI goals finish. [Round](evidence/v10-mppi-latch-2026-12-06/README.md)

December 6 Claude: **V2 Regulated Pure Pursuit keeps a reached goal position (implemented, experimental).** Isaac Bumperbot's `nav_dynamic` goal B swung through its heading for 70 s, 0.06 m from the goal, until the progress checker aborted it. Two Nav2 Humble behaviours combine here. RPP turns to the goal heading only within the goal checker's 0.07 m, and just outside it turns to face the goal point. The controller server also resets the stateful goal checker with every 1 Hz replan, so a reached XY is forgotten within a second. New `robot_lab_controller::GoalLatchingRPP`, the default wherever RPP runs, keeps turning to the heading once the position is reached and re-latches the checker's XY every cycle; it is released by a new goal or 0.15 m beyond the tolerance (`rpp_goal_latch:=false` restores Nav2's RPP). Three earlier variants (latch only, a slowed final turn, a one-off checker sync) each still stalled at the progress checker in 1–5 runs, and two aborted a goal; they are kept. The final version passed Bumperbot's mission 7/7: `nav_obstacle` on four backends and the Isaac `nav_dynamic` seed-3 cell three times, every goal latched once, with no progress failure or recovery. Labbot and A1 also passed. Stock RPP passed the Isaac cell 3/3 the same day, so the stall is intermittent. [Round](evidence/v2-goal-latch-2026-12-06/README.md)

December 6 Claude: **V8 MOLAR's CELISCA goal-B abort reproduced and fixed (implemented, experimental).** On November 15 and 22, goal B aborted once each with "Starting point in lethal space". MOLAR had stopped beside a pillar corner while turning into a 1.2 m gap, with its AMCL estimate 0.09 m towards the corner: inside the 0.31 m inscribed radius by estimate, 0.39 m clear by truth. The recovery's first step, Spin, refused to turn, and as the first step of a strict sequence that refusal ended the goal. Spawning MOLAR at that run's truth pose, with AMCL at its estimate, reproduced the abort at once. The shared spin trees (simple, arrival, lattice) now go on after a refused move: spin if possible, wait, back up 0.3 m, else drive 0.2 m forward, as the car and forward-arc trees already do. The reproduction then passed 3/3 (0.06–0.16 m by truth). The full CELISCA mission passed 3/3, and Bumperbot's `nav_obstacle` mission passed on Gazebo and MuJoCo; none of those five runs needed the recovery. A later CELISCA run hit the same lethal start naturally and recovered (Spin refused, Wait, BackUp, goal B 0.125 m). The robot can still stop beside that corner; the fix lets it recover, with one retry. [Round](evidence/v8-lethal-start-2026-12-06/README.md)

December 6 Claude: **V2/V9 walking people on every backend (implemented, experimental).** Scripted `<actor>`s were dropped by MuJoCo, PyBullet and Isaac, and `nav_dynamic`'s two moving boxes used a Classic form that Fortress ignores, so no map had a person a robot could see. New `robot_lab_utils/actor_motion.py` computes an actor's pose as Gazebo does (spline and rotation spline matched to ignition-common4 to 4 µm/5 µrad); MuJoCo moves a mocap body, PyBullet and Isaac kinematic bodies, which sensors always see and which push the robot with `actor_collisions:=true`. `nav_dynamic` now has three people pacing its passages. Isaac's lidar skipped every rigid body outside the map, so it saw none of them (0/522 scans) until that was fixed. Lidars then saw the people in 97–100 % of in-view scans on all four backends (Gazebo's skin reads +0.1 m beyond the stand-in). Bumperbot's mission with goals across two people's paths passed 12/12 on four backends, closest 0.41 m centre to centre (contact below 0.368 m); seeded goals passed 12/13, the Isaac failure a near-wall heading abort away from people, and one more Isaac run never started localization. With Bumperbot parked on a walker's path, `actor_collisions:=true` let the walker shove it on all four backends (0.46 m on Gazebo's 80 kg collider, 1.2–1.5 m on the kinematic stand-ins), and without it the walker passed through. [Round](evidence/v2-actor-maps-2026-12-06/README.md)

December 6 Claude: **V7 snake saved-map goals: three causes fixed, navigation still unreliable (implemented, experimental).** A side recorder on the coordinator's navigation run showed the snake's odometry within 1 % of truth, but AMCL started at the spawn pose after the wave's settling had crept the snake 0.10 m backwards, so Nav2 stopped 0.10–0.21 m short in `nav_empty`. New `gait_initial_pose.py` starts AMCL at the odometry origin composed with the current odometry, for every gait robot (0.03–0.10 m on the snake, 0.000 m on the legged robots). A reverse command flipped the serpenoid phase and jumped every joint target, which threw the snake 0.19 m past a reached goal; reverse now runs the same wave backwards. The snake goal checker is 0.10 m / 0.12 rad, inside the 0.15 m contract (at 0.04 m it dithered 0.064 m away until a progress abort). With all three the MuJoCo goal passed 1/3, every pass within 0.11 m; the failures shuffle forward and reverse near the goal, and forward-only planning also passed 1/3 and was reverted. Hexapod and octopod still pass; the centipede missed by 0.155 m and 10° with no correction applied. [Round](evidence/v7-snake-localization-2026-12-06/README.md)

December 3 Claude: **V9 recovery times measured from recorded runs.** For 133 fault runs since November 22, the estimate error against truth was computed from each TF bag, and recovery timed from the fault's end until the error stayed within 0.15 m and 5° for 2 s. Whole-mission scan noise barely moved the estimate; after an occlusion, a short range bias, a delay, outliers or wheel dropout it was back within 0.7 s. A 15 s scan blackout took 10.7 s and a wheel bias a median 6 s. Under the gyro bias AMCL alone recovered 8 of 15 runs (median 31 s; five never did, with errors up to 7–11 m), and relocalization at the 0.8 trigger 12 of 12 (median 0.4 s, worst 7.1 s). Under phantom-near the figures were 9/15 (median 21 s) without relocalization and 5/6 (1.7 s) with it. [Statistics](evidence/v9-recovery-stats-2026-12-03/README.md)

December 3 Claude: **V9 relocalization starts earlier (implemented, experimental, opt-in).** The search now starts once the 2 s score has been below 0.8 for 1 s (`relocalize_below`), not below the 0.6 verdict; the accept rules are unchanged. Over 30 runs: the gyro bias passed 11/12 on four backends (10/12 at 0.6, 3/12 without), with 8–14 smaller corrections per run; clean passed 12/12, three runs searched and none accepted; phantom-near passed 3/6 (2/6 at 0.6), with every accepted correction after the fault ended. Of 139 map→odom steps in the gyro runs, 129 reduced the heading error and two increased it. A 2 s gap between attempts still lets about 11° build up, so headings at the goals were 7–16°. [Round](evidence/v9-relocalize-trigger-2026-12-03/README.md)

December 3 Claude: **V9 relocalization on Gazebo and Isaac; Isaac wheel faults (implemented, experimental).** With `localization_relocalize:=true` the gyro bias passed Gazebo 2/3 (was 0/3) and Isaac 2/3 (was 1/3); clean runs stayed 6/6 with no attempt. Over four backends the gyro bias now passes 10/12 with relocalization against 3/12 without; a later MuJoCo rerun of seed 1 failed by 1.3° of heading. Corrections start only below a 0.6 score (12–15° of heading error), so goals near the 15° limit depend on timing. The round found a health-node bug: on Isaac the EKF transform trailed every scan by 33–50 ms, every lookup at the scan's stamp failed, and no scan was judged. The node now judges the newest of its last 30 scans whose estimate is known, and logs why scans go unjudged. The Isaac wheel strata passed 6/6 (wheel-bias cost resume A 70–81 s against 26–31 s), so wheel faults have now run on all four backends. [Round](evidence/v9-relocalization-gazebo-isaac-2026-12-03/README.md)

December 3 Claude: **V4 B2 passes 3/3 on MuJoCo with a tighter goal circle (implemented, experimental).** B2's gait does not walk below a 0.4 m/s command, so Nav2 stopped it on entering the 0.25 m goal circle, and its 0.08–0.17 m localization error left two goals 0.32 and 0.42 m off in truth. With `xy_goal_tolerance` 0.15 the legged mission passed 3/3 (truth errors 0.065–0.261 m), with no recovery or loop. [Round](evidence/v4-b2-goal-tolerance-2026-12-03/README.md)

December 3 Claude: **V4 forward-arc robots back away from walls (implemented, experimental).** On 11-22 the Gazebo Go2 stopped after a cancel beside a wall inside the global costmap's lethal zone, and both goals aborted; it reproduced this morning. The forward-arc tree only cleared the local costmap and waited, and a forward step was refused because the wall was ahead. The tree now backs away 0.3 m at 0.25 m/s (Nav2 BackUp), else steps forward 0.3 m, else waits, with two retries. Go2 passed 12/12 on Gazebo, MuJoCo and Isaac (6/9 on 11-22); a back-up ran in 3 Gazebo runs after a failed plan, and each next plan succeeded. B2 on MuJoCo now reaches goal B in all three seeds but still ends outside the 0.30 m judge radius (0/3; end accuracy open). A custom escape plugin for a start pose already in collision was built first. A MuJoCo probe showed that Nav2 clears the footprint in the local costmap, so its special case never applies; it was removed. [Round](evidence/v4-escape-recovery-2026-12-03/README.md)

December 3 Claude: **V9 the health monitor relocalizes AMCL (implemented, experimental, opt-in).** `localization_relocalize:=true` makes the health monitor act. After 1 s degraded, it searches 1 m and every heading around the estimate for the pose where the scan fits the map, and sends it to AMCL on `/initialpose`. A pose must fit at least 0.8 and beat the estimate by 0.25, and may move the estimate at most 0.3 m plus 0.3 × the travel since the last healthy score. On 791 recorded R7.3 scans it never moved a truth pose and recovered every accepted 0.3–1 m / 20–90° error correctly. Live on PyBullet and MuJoCo (Bumperbot `nav_obstacle`, seeds 1–3): gyro-bias 6/6 (was 2/6), clean 6/6 with no attempt, phantom-near 2/6 (was 0/6). The gate refused 8–15 moves per run during the scan fault, then one correction per run fixed the 0.6–1.1 m error AMCL had taken from the faulted scan. Judged by truth, no relocalization made the estimate worse; the three steps that did were AMCL following the faulted scan. Without the gate, one run moved a good estimate 0.73 m. Default off until Gazebo, Isaac and other maps are measured. [Round](evidence/v9-relocalization-2026-12-03/README.md)

December 3 Claude: **V9 wheel-odometry faults on Gazebo (implemented, experimental).** Gazebo's wheel odometry comes from the diff-drive controller inside its ros2_control plugin, which the bridge does not carry, so the launch refused wheel scenarios. The launch now gives that plugin a `<ros><remapping>` to the relay input, read from the controller names in its parameters file; any other unbridged output is still refused. On the Bumperbot `nav_obstacle` mission, seeds 1–3: wheel-bias 3/3 with resume A at 53–65 s against 23–26 s clean, wheel-dropout 3/3 with no measurable effect, no recovery behaviours, goals within 0.16 m. [Round](evidence/v9-gazebo-wheel-faults-2026-12-03/README.md)

December 1 Claude: **V9 gyro bias on Gazebo and Isaac.** The 0.1 rad/s gyro bias failed Gazebo 0/3 and Isaac 1/3 (Isaac clean on wheel odometry 3/3), so it defeats all four backends. The health monitor flagged 4 of the 6 truth-failed reported successes; it missed a goal 6.9 m off whose scan matched the map at a wrong pose in nav_obstacle's repeating structure and a 38° heading error still averaged with earlier good samples, and flagged one passing goal. Over all walled-world V9 rounds it has flagged 9 of 11 truth-failed successes with 2 false alarms. The GUI's Live Monitor now shows the verdict and score. [Round](evidence/v9-gazebo-isaac-faults-2026-12-01/README.md)

December 1 Claude: **V9 scan faults on Gazebo and Isaac.** The November 28 scan strata now cover all four backends. Gazebo: clean, scan-delay and near-outliers 3/3, phantom-near 0/3. Isaac: clean and scan-delay 3/3, near-outliers 1/3 (RPP collision stops on phantom points with the estimate within 0.07 m of truth), phantom-near 0/3. On nav_obstacle the health monitor flagged both Gazebo goals reported reached 0.84 and 0.90 m off in truth and scored every passing goal ≥ 0.855 — 5 of 5 truth-failed successes flagged in walled worlds so far. [Round](evidence/v9-gazebo-isaac-faults-2026-12-01/README.md)

December 1 Claude: **V10 control cross-track rise analysed.** The 30 paired October/November Gazebo control bags give a small but systematic rise: +0.44 cm mean cross-track (paired t 3.3, 22 of 30 trials). Plan turning, truth and command rates are unchanged except MPC/NMPC (−0.7/−1.0 Hz, their rises are largest); AMCL's error against truth is 7–9 cm in both rounds and correlates only weakly (r 0.28). The rise is seed-dependent. Not bisected. [Analysis](evidence/v10-control-crosstrack-2026-12-01/README.md)

December 1 Claude: **V2 two warehouse maps made navigable (implemented, experimental).** warehouse_demo and bigger_warehouse had placeholder grids with no free cell. Generated two-slice 0.05 m grids now pass every review check after a generator fix (odd cell counts put the origin half a cell off; grids are now even-sized), and both spawns are 0.1 m. Bumperbot's mission passed 8/8 on Gazebo, MuJoCo, PyBullet and Isaac, and simple_office's lower spawn passed 3/3 on MuJoCo, PyBullet and Isaac. The health monitor scored 1.0 off Gazebo but 0.29–0.54 on Gazebo in these open worlds despite good localization. residential_demo's spawn lay inside the coffee table; with a grid seeded at (0, −1.2) and the ground spawn moved there, its mission passed 4/4. [Round](evidence/v2-spawn-height-2026-12-01/README.md)

December 1 Claude: **V2 Gazebo cells: the simple_office drift explained and fixed (experimental).** Gazebo small_house passed 3/3 on seeds 1–3 (the cell is 4/6 across rounds). Gazebo simple_office had failed every run (0/5) with AMCL drift. Comparing odometry with truth showed a 12–45° heading error within the first 10 s, only in this world: it spawned Bumperbot at z 0.5 m, the robot landed 16 mm into the floor and spun its wheels for 6 s while wheel odometry integrated 1.3 m and 42° of motion that never happened. With the spawn at 0.1 m (as the nav worlds) the odometry error stays below 1° and the cell passes 2/3; one goal still drifted 0.55 m in the wall-less room. Floor friction and a box floor were tried first and did not help. The health monitor flagged three of four truth-failed successes in the first round but scores this sparse room low even when localized. [Round](evidence/v2-gazebo-health-2026-12-01/README.md)

December 1 Claude: **V9 localization health monitor (implemented, experimental).** `localization_health:=true` starts a monitor that scores the fraction of scan endpoints within 0.15 m of the map at the map-frame estimate, averaged over 2 s, and publishes `/localization/health`; the mission checker records it with each goal result. Calibrated on the six R7.3 bags (2755 scans): at the truth pose no scan fell below 0.6, while 87 % fell below at 0.5 m and 90 % at 20° off. Live on PyBullet (clean, phantom-near, gyro-bias, seeds 1–3) it flagged all three reported successes that failed in truth (99°, 8.94 m, 21° off) and none of the six clean goals; one flag fell on a passing goal whose estimate was 11° off. It reports only; acting on the flag remains. [Round](evidence/v9-localization-health-2026-12-01/README.md)

December 1 Claude: **V10 R7.3 live scan replays repeated.** The October Gazebo and MuJoCo nav_maze bags were replayed again at 8db377f5 with October's commands (plain, biased odometry, wrong-pose recovery). Every accuracy field matches October exactly; median per-scan compute is 0.89–1.00× October's. [Round](evidence/v10-live-replays-2026-12-01/README.md)

December 1 Claude: **V5 X500 spawn-height probe (implemented, experimental).** `scripts/probe_flight_spawns.py` resolves the X500 spawn as the launch does (flight_spawn, runtime takeoff pad) and ray-casts the takeoff check's static collision scene under the centre and four feet. It fails geometry inside the 5 cm unswept support band, missing support and floating starts. All 33 worlds the registry offers to aerial robots pass; 23 others are recorded, not judged. With the pre-fix small_warehouse spawn it reports the GroundB face 34 mm above z = 0, the November 28 fault. Static geometry only; flights remain the qualification. [Probe](evidence/v5-flight-spawn-probe-2026-12-01/README.md)

December 1 Claude: **V9 faults on PyBullet (implemented, experimental).** The MuJoCo scan and odometry/IMU fault protocols ran unchanged on PyBullet: clean 3/3 (and 3/3 on wheel odometry), phantom-near 0/3, scan-delay 3/3, near-outliers 3/3 (MuJoCo 2/3), gyro-bias 1/3, wheel-bias 2/3 (MuJoCo 3/3), wheel-dropout 3/3. Scan delay and outliers caused no recoveries on PyBullet. Nav2 reported three more goals reached where truth disagreed: both phantom-near seed 1 goals (0.84 and 0.63 m off) and gyro-bias seed 3 (89° off heading). With MuJoCo's 7.05 m case that is four goals in three runs; a localization health check is the open item. [Round](evidence/v9-pybullet-faults-2026-12-01/README.md)

December 1 Claude: **V7 fleet reset during a mission (implemented, experimental).** Through the coordinator, every fleet reset that reached a running fleet Nav2 mission passed by truth, 11/11: fleet_demo (Bumperbot + labbot) ×3 and four (×5), six (×2) and eight (×1) Bumperbots. Members returned within 3 cm and 0.03 rad and settled for 1 s of simulation time, the world clock kept running and each result was invalidated. Fixes found on the way: the coordinator refuses resets of finished runs (a late reset had overwritten a four-member success); shared-world controller spawners get 60 s switch/service timeouts (the 5 s default shut an eight-member session down); the readiness stall window (`readiness_stall_s`) and the fleet workload startup deadline (`startup_s`) are configurable. One of two eight-member missions stopped itself when a member's feedback went stale at ~1040 % CPU, so eight members are this host's limit. [Round](evidence/v7-fleet-reset-during-mission-2026-12-01/README.md)

December 1 Claude: **V11 simulator-applied seeds (implemented, experimental).** The concurrent coordinator passes its job seed to Gazebo as `sim_seed`, refuses a command whose own `sim_seed` differs, and records that MuJoCo, PyBullet and Isaac (exact sensors) have no simulator random source to seed. The Nav2 workload's result now reports the applied seed. Two Gazebo jobs with seed 42 passed and logged "simulation seed 42"; their goal errors differ, as the seed fixes sensor noise rather than whole trajectories. [Round](evidence/v11-simulator-seed-2026-12-01/README.md)

December 1 Claude: **V11 reset during a workload (implemented, experimental).** The coordinator's reset, called 20 s into a running Nav2 workload, passed 6/6 on MuJoCo (2), PyBullet (2), Gazebo and Isaac: every `/robot_lab/reset` was acknowledged in 1.4–2.8 s, truth put the robot back at spawn (within 0.6 mm and 0.001 rad), the mission result was invalidated rather than scored, and cleanup completed. The job ends about 2 s after the reset, so longer post-reset behaviour was not observed. [Round](evidence/v11-reset-during-workload-2026-12-01/README.md)

December 1 Claude: **V9 AMCL random-particle recovery (implemented, experimental, not adopted).** The opt-in `amcl_recovery:=true` (recovery_alpha_slow/fast 0.001/0.1) left clean runs at 3/3 and dropped the gyro-bias missions to 0/3 (1/3 without it): one seed missed the 15° heading limit by 0.43°, one still never settled on the goal heading, and one relocalized onto a pose 2.9 m wrong. The default stays off. [Round](evidence/v9-amcl-recovery-2026-12-01/README.md)

December 1 Claude: **V9 odometry and IMU faults (implemented, experimental).** With the EKF on measured wheel odometry and the IMU (`odometry_source:=wheels`) on the MuJoCo Bumperbot mission: clean 3/3, a 0.1 rad/s gyro bias 1/3, a 0.1 m/s wheel-velocity bias 3/3 (resume A 50–78 s against 24–27 s clean), 90 % wheel-odometry dropout 3/3. Under the gyro bias one seed never settled on the goal heading, and on another the yaw estimate ended 86° off and Nav2 reported goal B reached 7.05 m away in truth. The round found that the fault relay published best-effort, so the EKF's reliable IMU input received nothing; it now publishes reliable (the scan rounds were unaffected). [Round](evidence/v9-odom-imu-faults-2026-12-01/README.md)

December 1 Claude: **V10 State Lattice near-goal fallback (implemented, experimental).** The lattice planner now has a Smac 2D `NearGoal` planner and its own tree: a lattice replan that fails within Nav2's `GoalReached` distance (0.25 m) is finished by the 2D planner. On the same maze protocol the lattice reached 14/15 goals (10/15 on November 28). The fallback took over five failed replans on four goals, all reached without recoveries; the one abort was an RPP collision stop 0.69 m off. Paths stay long (up to 46.6 m for an 8.5 m goal). [Round](evidence/v10-lattice-fallback-2026-12-01/README.md)

November 28 Claude: **V10 four more global planners (implemented, experimental).** On the R7.6 Gazebo maze protocol, NavFn and robot_lab Voronoi reached 15/15 goals, Smac State Lattice 10/15 and Smac Hybrid-A* 8/15. A* (15/15) and Dijkstra (14/15) were re-run in the same round as references. Hybrid-A* timed out circling: the launch gives a differential-drive base the car DUBIN 0.4 m search. Lattice replans from just short of the goal found no path. Voronoi kept 0.33 m clearance with 1.2× longer paths. Diff-drive bases now get a 0.15 m Hybrid-A* radius, and Hybrid-A* then reached 15/15 (33.5 s median). [Round](evidence/v10-more-planners-2026-11-28/README.md)

November 28 Claude: **R14.3 F100 bilateral grasp in the Gazebo Harmonic fixture (implemented, experimental).** The pad sensors publish on Gazebo's scoped topics, so the earlier contact stage heard nothing. Bullet Featherstone credits contacts to the wrong collision, so contact is judged per finger link. Codex's 40 mm test cube hit the `left3` linkage bar. With the real 40 × 40 × 90 mm short block clear of that bar, a free 40 g block is held at 3.03 N on each finger and slips 0.47 mm under a pull-out of 4× its weight. [Receipt](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-bilateral-contact-2026-11-28.json)

November 28 Codex: **R14.3 unloaded F100 on the full Harmonic chassis.** Seven force-limited native position drives stabilized the mounted arm and jaw under gravity. The unladen jaw settled at 0.550 rad open and within 0.000034 rad of closed, with 0.0000063 rad maximum follower error. Independent odometry measured 451 mm forward and 111 mm laterally. The lateral test remains below the 150 mm gate. The manual ROS control adapter is experimental. The loaded mounted grasp and normal Gazebo GUI fetch remain open. [Mounted test](evidence/r143-pro630-f100-2026-11-20/README.md#mounted-harmonic-test)

November 28 Codex: **R14.3 Harmonic unsupported hold and carry.** The mounted F100 held the 40 g short block under gravity after cradle removal and drove 271 mm. The monitored finger-link forces stayed above 2.47 N. The logged block position moved at most 3.3 mm relative to the measured flange. The fixture stopped before release at a world-translation gate, now replaced with a flange-relative check. Supported release and the regular GUI fetch remain open. [Mounted carry](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-mounted-unsupported-carry-2026-11-28.json)

November 28 Codex: **R14.3 assisted mounted Harmonic carry and release passed.** The fixture established bilateral grasp under gravity, removed the pickup cradle and drove 271 mm. The flange-relative drift was at most 3.4 mm. The 40 g block settled on the delivery support with 0.392 N measured support load and zero finger-link load in the release window. The standard Gazebo GUI fetch remains open. [Mounted release](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-mounted-supported-release-2026-11-28.json)

November 28 Claude: **R5.9 loaded Stretch delivery: 3 of 3 (implemented, experimental).** With Codex's lift-from-pad-midpoint recipe, the unchanged `qualify_stretch_loaded_gui.py` completed all 14 steps three times in the normal MuJoCo GUI: camera pickup, stow, 1.2 m loaded Nav2 transit, approach, lower and open on the delivery bench, object check and retreat. Both pads stayed loaded during the carry (at least 0.72 N), both costmaps acknowledged the loaded outline, the release was supported by `environment_delivery_bench_collision`, and the base settled 0.078-0.090 m from the goal. [Run 1](evidence/r59-stretch-camera-2026-11-27/gui-loaded-delivery-run1-2026-11-28.json) · [Run 2](evidence/r59-stretch-camera-2026-11-27/gui-loaded-delivery-run2-2026-11-28.json) · [Run 3](evidence/r59-stretch-camera-2026-11-27/gui-loaded-delivery-run3-2026-11-28.json)

November 28 Codex: the original Stretch carried the camera-picked cylinder
1.13 m through the normal MuJoCo GUI. Both costmaps acknowledged the loaded
outline. The measured base settled 98 mm and 0.029 rad from the goal with
opposing pad contact. The center-bench reach then exceeded the stopped
arm's workspace. The GUI now lets an operator offset a named support
target and align it to the telescope. A planning replay at the measured
arrival found collision-inspected approach and descent routes. The physical
release remains pending.
[Odometry frame diagnosis](evidence/r59-stretch-camera-2026-11-27/gui-loaded-nav-frame-diagnosis-2026-11-28.json) · [Loaded transit](evidence/r59-stretch-camera-2026-11-27/gui-loaded-nav-baseframe-2026-11-28.json) · [Bench planning replay](evidence/r59-stretch-camera-2026-11-27/delivery-bench-planning-replay-2026-11-28.json).

A later replay closed on the cylinder with 1.84 and 1.86 N on the pads
and stopped when the lift's world XYZ target was unreachable. The pickup
recipe now lifts from the measured pad midpoint along the source lift axis
and keeps the grasp orientation. The task still checks opposing contact
before lift and physical custody before base motion.
[Lift diagnosis](evidence/r59-stretch-camera-2026-11-27/gui-held-lift-center-refused-2026-11-28.json).

November 28 Codex: a fixed-flange F100 component on Gazebo Harmonic tracked
all five passive followers from one effort-controlled shaft. The shaft
responded to a 0.05 N·m external wrench on a follower. The prior run
oscillated with the original link inertias. Bilateral contact and the full
mobile Gazebo workflow remain open. The mounted model now passes SDF 1.11
validation and the isolated Humble controller plug-in links to Harmonic.
[Fixture and model evidence](evidence/r143-pro630-f100-2026-11-20/gazebo-harmonic-linkage-fixture-2026-11-28.json).

November 28 Codex: Isaac completed the normal F100 GUI short-block fetch
with bounded native gravity compensation. Residual alignment was 0.96 mm,
lift was 47.5 mm, and maximum carry drift was 15.4 mm. The block remained
stable on the drop table and the base backed away 0.577 m. The GUI scope
matches the measured model, map and opt-in Isaac settings.
[Isaac full-fetch receipt](evidence/r143-pro630-f100-2026-11-20/isaac-gui-full-fetch-2026-11-28.json).

November 27 Codex: the experimental PyBullet F100 profile completed its
normal-GUI fetch in 265.22 s. The block lifted 44.3 mm, drifted at most
8.5 mm during carry, was stable and inside the drop table after release,
and the base backed away 0.571 m. This screen used the short-block fixture
and the installed PyBullet profile with experimental workflows enabled.
[PyBullet full-fetch receipt](evidence/r143-pro630-f100-2026-11-20/bullet-gui-full-fetch-2026-11-27.json).

November 27 Codex: an experimental normal Isaac GUI F100 trial reached
the final `clear` stage, after the carry and supported-release gates. The
950 s wall budget stopped the qualifier before the back-away stage yielded
a terminal result. The qualifier now records its resolved profile and
observed stage transitions separately from mission acceptance.
The installed-profile repeat stopped at close with 5.998 N on the left and
0 N on the right.
[Isaac terminal-timeout receipt](evidence/r143-pro630-f100-2026-11-20/isaac-gui-final-clearance-timeout-2026-11-27.json) · [One-sided repeat](evidence/r143-pro630-f100-2026-11-20/isaac-gui-replayed-one-sided-close-2026-11-27.json).

November 27 Codex: the installed URDF Panda GUI offers the **Stepped
part** workcell variant. A compiled pick/place plan used the declared
post as the grasp surface and rejected a destination that would only
support the post. A contact test detected the separate foot collider.
The November 27 trial lifted 65.1 mm and stopped during the hold. On
November 28, with ten NoSlip iterations, the GUI lifted 99.6 mm with
0.5 mm hold drift and reached the table inside its support. The then-current
check rejected the part's stationary 17.8° heading change. The release
checker now measures uprightness and rotation through the settling period.
The normal GUI replay then completed pickup and supported release in
31.63 s, with a 99.5 mm lift and 0.8 mm hold drift.
[Procedure](../tutorials/urdf-arm-pick-place.md#pick-a-stepped-part) · [NoSlip diagnosis](evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-stepped-part-settled-heading-2026-11-28.json) · [Completed trial](evidence/r57-urdf-arm-pick-place-2026-11-17/mujoco-gui-stepped-part-place-2026-11-28.json).

November 28 Codex: the Stretch camera trial with a 16 mm reach correction
produced 1.06 N and 1.41 N at its pads before the environment penetration
guard stopped it. The metered close now holds the attained reference once
the measured loads meet the configured support margin. A normal GUI run
then completed all 13 local steps. It measured 0.946 N and 0.963 N while
holding the cylinder unsupported, retracted the arm and released onto the
Pickup bench. The matching model and scene offer a tested pinch offset.
[Offset diagnosis](evidence/r59-stretch-camera-2026-11-27/gui-offset-penetration-stop-2026-11-28.json) · [Completed trial](evidence/r59-stretch-camera-2026-11-27/gui-camera-pick-supported-release-2026-11-28.json).

November 28 Codex: a PyBullet fixed-arm workcell can now publish the
configured overhead RGB-D stream and optical transform. The first normal
GUI trial found an ambiguous color. After excluding the brown tables by
their measured hue, the normal GUI completed the camera-guided cube
pickup and supported release in 39.74 s with 0.8 mm camera position error.
[Procedure](../tutorials/urdf-arm-pick-place.md#pick-the-cube-with-the-workcell-camera) · [Completed trial](evidence/r57-urdf-arm-pick-place-2026-11-17/pybullet-gui-workcell-rgbd-2026-11-28.json).

November 21 Codex: the F100 now offers Isaac Display. Its normal GUI
reached both presets on `nav_empty`, with all five passive followers,
and measured 53.995 mm for a 54 mm request. Loaded grasp and transport
remain pending.
[Isaac GUI evidence](evidence/r143-pro630-f100-2026-11-20/isaac-gui-gripper-confirmed.json).

November 21 Codex: the F100 completed a normal MuJoCo Navigation GUI fetch
on `mobile_fetch_lab_f100`. It lifted the block 46.4 mm, used two loaded
costmap confirmations and an owned Nav2 transit, docked after a measured
stop, released the block on the table and backed away 0.576 m. The updated
GUI marks this measured screen on the matching installed model.
[Navigation evidence](evidence/r143-pro630-f100-2026-11-20/README.md#complete-gui-navigation-fetch).

November 21 Codex: native Stretch can build camera-based reaches for a
declared upright cylinder in the installed Mobile manipulation lab variant.
The executor checks the live camera receipt against the compiled collision
shape and dimensions before planning. Camera transport and recipe tests
pass. A live cylinder pickup, transport and supported release remain open.
[Camera tutorial](../tutorials/rgbd-object-targets.md).

November 21 Codex: the Pro630/F100 completed a normal MuJoCo Display GUI
fetch on `mobile_fetch_lab_f100`. It lifted the 40 g block 46.3 mm, carried
it to the drop table, released it with 0.1 mm support height error, and
backed away. The GUI marks this Display screen on the matching model.
The ordinary PyBullet Display GUI on `nav_empty` measured both presets
and a 53.997 mm opening for a 54 mm command. All five followers tracked
the source shaft. The loaded PyBullet mission remains pending.
[Fetch evidence](evidence/r143-pro630-f100-2026-11-20/README.md#complete-gui-fetch).

November 20 Codex: the **myAGV Pro + myCobot Pro630** family now includes an
official-mount F100 variant. Open and Close passed through the normal GUI
in MuJoCo `nav_empty`, with all five followers observed. The bare arm and
F100 variants both completed a GUI source-flange move in MuJoCo. The F100
variant has CAD-derived pad contacts and accepted a 54 mm opening command
in the live GUI. Experimental fetch and a short-block map are available.
The private pickup plan passes, and a live GUI run reached closure. The
loose block slid sideways before lift. The metered retry reached closure
before it was stopped to leave the simulator slot to another trial.
[F100 receipt](evidence/r143-pro630-f100-2026-11-20/README.md).

November 20 Codex: MuJoCo caches a conservative shortlist for static flex
culling in larger worlds. A wall-contact comparison kept identical motion
and contacts. Median culling calculation time was 345 µs before and 85 µs
after in a 208-bound, 32-geom benchmark. The profiler now exposes the culling
phase. Live Celisca and hospital real-time factor measurements remain pending.

November 20 Codex: Arm pick-and-place now has a **Cylinder on its side**
variant in the existing GUI map family. The planner closes across the
measured cylinder axis and checks the whole object footprint on the table.
Private Panda plans pass in both orientations. Isaac has a free-cylinder
adapter. Live side-lying pick and place was measured on December 24.
[Pick-and-place guide](../tutorials/urdf-arm-pick-place.md).

November 20 Codex: direct tracked and Fleet launches now tag their children
with a unique run ID and start the detached cleanup watcher. The watcher
cleans up processes from its run after launcher loss. A subprocess check
measured that exit, and an actual ROS launch confirmed the Fleet executable
wrapper. Gazebo mission qualification remains separate.

November 20 Codex: TIAGo's Isaac gripper now uses compliant linked jaws and
paired targets to address the recorded closure drift. Source actuator caps,
measured skew and Stop checks remain in the control path. The installed
Isaac 6.0.1 schema and source-contract checks pass. A physical fetch run remains
pending. [TIAGo guide](../tutorials/tiago.md).

November 20 Codex: TIAGo fetch waits for a terminal Nav2 result and a measured
base stop before docking. Stop handles delayed action acceptance and keeps
new fetch requests gated until the old action ends. Focused action-transition
checks pass. Repeats of the live fetch remain pending. [TIAGo guide](../tutorials/tiago.md).

November 20 Codex: TIAGo loaded fetch waits for matching local and global
costmap polygons before sending Nav2. It cancels if either receipt goes
stale. The loaded polygon stays active during docking and after an interrupted
carry. It projects the source robot collision geometry at measured joints and
the measured payload pose. Compiled source and geometry checks pass. Live
consumption on a new fetch remains pending. [Pick-and-place guide](../tutorials/urdf-arm-pick-place.md#fetch-with-tiago-mobile-manipulation).

November 20 Codex: Fleet goals now stay bound to the member's acknowledged
floor map. Nearest-idle allocation and coverage account for floor boundaries,
and the Fleet GUI displays the confirmed floor. Shared-world Fortress servers
and clients also inherit the launch lifetime. 78 focused checks passed, two
skipped, and three packages built. Mixed-floor missions and full simulator
shutdown remain experimental. [Fleet guide](../tutorials/fleet-infrastructure.md).

November 20 Codex: [MOLAR fleet cargo](evidence/r11-molar-fleet-cargo-2026-11-20/README.md)
adds an optional loose 0.5 kg box and a measured on-deck motion interlock
to the Fleet editor. One run boards the Gazebo lift with the box retained
in 184/184 samples. The run stopped before the ride so another simulator
could use the host. 63 focused checks and three packages pass. A loaded
round trip remains pending.

November 20 Codex: [MOLAR completes the Open-RMF lift round trip](evidence/r11-molar-rmf-return-2026-11-20/README.md)
on the revised Gazebo `fleet_facility` in 223.7 s. The wider upper landing
and separate waiting-point Spin keep the turn clear of the closed gate.
The probe verifies both floor maps and settled arrivals within 7.5 cm.
43 focused checks pass. This is one robot without payload.

November 20 Codex: MOLAR's [Open-RMF lift graph](evidence/r11-molar-rmf-2026-11-20/README.md)
uses the model's approach, boarding and exit positions. A guarded Nav2
Spin replaces the in-car position goal. One Gazebo SDK L0 → L1 trip
settles on `map_L1.yaml` in 114.9 s; the reverse leg still meets the
scan guard before the closed gate. Native Facility transport already has
separate measured round trips.

November 20 Codex: TIAGo's MuJoCo **Mobile arm** page can copy the measured
tool pose, jog target XYZ in the base frame and **Plan pose → Execute plan**.
The 20 mm `nav_empty` GUI reach settled at 0.15 mm position error, with
head/fingers held. This is a manual endpoint reach in one rigid scene.
[Guide](../tutorials/tiago.md#move-the-tool-by-xyz-in-mujoco) ·
[Measured receipt](evidence/tiago-cartesian-2026-11-20/README.md).

November 14 joint-planning continuation: TIAGo's normal MuJoCo **Mobile arm**
page now separates **Plan targets / Plan Home** from **Execute plan**. The
planner uses a private compiled source/world snapshot, bounded configuration
detours and the same reduced joint slew as the original servos. Live source/
scene/start/contact/tracking/lease guards and Stop are retained. Actual GUI
head/torso/arm/finger plans execute, and GUI Stop interrupts a second route;
100 final checks and three package builds pass. This is joint-target planning
on one backend, not Cartesian IK, a TIAGo obstacle/grasp mission or other-map/
backend qualification. Those R5.9 tasks remain open.
[Guide](../tutorials/tiago.md#plan-joint-targets-in-mujoco) ·
[receipt](evidence/tiago-joint-planning-2026-11-14/README.md).

November 14 TIAGo continuation: the complete official PAL Humble PMB2/arm/
parallel-gripper source is installed as one normal GUI robot, with five pinned
Apache-2.0 dependencies and twelve independent Mobile arm channels. Existing
Drive, Stop, heartbeat and mutual motion gates are reused. GUI-derived Display
screens measure head/torso/arm/finger control, forward and Stop in MuJoCo
(0.297 m, 55 RGB frames), PyBullet (0.449 m, 56 frames) and Isaac (0.377 m,
46 frames). Isaac ports actual-pose gravity with floating root-column handling,
original caster contacts and wheel-loss units while keeping source effort
limits. 125 focused checks and four package builds pass. These are short
control screens, not complete source manipulation or
SLAM/navigation missions. Source degenerate inertias, backend regularization,
tiny-mass bounds and rest-contact exclusions are declared. Source-specific
collision planning, object/custody, payload footprints and map workflows
remain R5.9 implementation work. [Guide](../tutorials/tiago.md) ·
[receipt](evidence/tiago-2026-11-14/README.md).

November 14 unmarked-object continuation: native mobile recipes now offer
**RGB-D colored boxes**, using aligned RGB/depth/calibration and image-time TF.
Known-size upright boxes have separate source-bound observations from camera
markers; invalid or missing observations never select simulator geometry.
The unmarked cube is installed as a variant of the existing manipulation map,
and normal GUI selection/autofill is checked without motion. An actual MuJoCo
observer-camera fixture measures 0.494 mm center error. This is implemented
perception, not a complete native robot camera/grasp mission or general object
recognition. Four actual native Stretch camera frames also detect the cube
after head-only source-motor commands; the startup base interlock remains.
52 focused checks, updated GUI feedback checks and four package builds pass.
[Guide](../tutorials/rgbd-object-targets.md) ·
[Measurement and source scope](evidence/unmarked-rgbd-2026-11-14/README.md).

November 14 Codex manipulation continuation: camera-marker point targets are
implemented for native mobile recipes, with explicit GUI selection, image-time
TF and source/scene/plant/freshness gates. The actual rendered marker fixture
measures 2.523 mm position error; this is separate from a robot mission.
[Camera receipt](camera-object-targets-2026-11-14.md).

Panda's **Automatic pick / place** panel sequences existing actions/plans,
source-aware box grasps and sustained physical custody checks. One normal GUI
Panda/MuJoCo/`mobile_manipulation_lab` run completed two cycles and all 38 stages,
including unsupported grasp retention, supported release and retreat in each.
[Measured source-specific receipt](evidence/manipulation-2026-11-14/README.md).
Other objects/backends remain unqualified. UMI Hand controls
now request source-axis lift/hold/lower and sustained supported release, with
finger-relative slip/rotation and Stop/watchdog guards. Source closure direction,
distal-pad fixture geometry and bounded mount gravity support are repaired.
One pinned UMI component lifts 49.0 mm, returns to actual support with 1.52 mm
seating and releases; 38 hand checks and three package builds pass. Normal GUI
UMI and wider hand/backend missions remain. [Panda guide](../tutorials/panda-object-tasks.md) ·
[Hand workflow](../tutorials/native-hand-controls.md#source-axis-object-transport).

November 15 Claude: worlds (I16, R6.6/R6.2), implemented and experimental:
- **[Gazebo example review](evidence/r66-fixture-review-2026-11-15/README.md):** all 100 Gazebo Fortress example worlds are now classified from their own content. 95 of 99 load headless.
- **Fuel licences:** all 80 Gazebo Fuel models they use are CC0 or CC-BY 4.0.
- **Installed:** 16 more worlds with occupancy grids, including Fuel's heightmap, lightmap and mesh scenes (34 installed worlds).
- **[Actors that collide](evidence/r62-actor-colliders-2026-11-15/README.md):** `actor_collisions:=true` gives every scripted Gazebo actor a moving body. A walking person pushed a box 3.41 m that it used to pass through. No robot-contact run yet. Since 12-06 actors also move on MuJoCo, PyBullet and Isaac ([V2 actor map](evidence/v2-actor-maps-2026-12-06/README.md)).

November 15 Claude: [the car course passes in all 12 cells (R5.5/I14)](evidence/r55-car-course-2026-11-15/README.md): three steering geometries on four backends, plus one repeat, 13 of 13 runs. The two round-62 slalom aborts came from the path follower's 0.8 m lookahead cutting the first S-curve to within 5–6 cm of a cone. A 0.6 m lookahead keeps 0.08–0.14 m. A forward escape now follows a blocked back-up. Parking ends within 0.10 m and 4.5°. One run per cell; repeats remain validation.

November 15 Claude: [vendor controllers for imported robots (R3.6/I15)](evidence/r36-vendor-controllers-2026-11-15/README.md) are implemented, experimental:
- **Booster T1:** walks in MuJoCo with the vendor's own trained policy (booster_gym, Apache-2.0).
- **Unitree G1, H1 and H1_2:** their vendor policies were already wired but were still listed as display-only; they now count as controllable.
- **Walking screen:** all four stayed upright. T1 and G1 walked within 0.02 m of the requested 0.72 m; H1 tracks forward commands poorly.
- **Display reasons:** display-only robots 77 → 73, and their reasons now name a controllable sibling model when the family has one.
- **Asset audit:** a per-model license, mesh, texture and skin audit passes 114 of 163 profiles. The 48 robot_assets models ship no license at all.
- **Still display-only:** 47 legged models need trained policies, and 19 URDFs have no control interface.

November 14 Claude: [MuJoCo speed (P4/I18)](evidence/p4-mujoco-culling-2026-11-14/README.md) is implemented, experimental:
- **Changes:** world flexes collide only near moving bodies (identical contacts, 35 % faster step); each tick lasts exactly the simulated time it advances (every world had been capped at 0.96 real time); late wake-ups are paid back; scan and camera render on their own thread.
- **Live nav real-time factor:** Labbot celisca_floor_1 0.675 → 0.806, celisca_floor_2_furniture 0.989, hospital 0.344 → 0.431, nav_obstacle 0.983.
- **Still below real time:** the large worlds, because MuJoCo updates every static flex vertex every step.

November 14 car GUI continuation: **Drive & limits → Park at a map pose**
provides estimated-pose copy, X/Y/heading/budget and explicit Park/Cancel for
the three Ackermann variants in Navigation. Runtime now requires current
instance, active Nav2, fresh localization/costmap and an operator lease;
correction sweeps the authored footprint and checks final tolerances. **85
focused checks and three builds pass.** An actual installed normal-GUI
Ackermann / `nav_empty` / PyBullet screen finished with independent body error
**0.04804 m / 0.47770°**. Removing the parking heartbeat interrupted another
goal; observed body speed fell below 0.05 m/s within **1.749 wall seconds**.
The initial navigator-startup rejection is retained and fixed by the lifecycle
gate. [Guide](../tutorials/car-parking.md) ·
[receipt and scope](car-parking-gui-2026-11-14.md). The two slalom failures,
other car profiles/maps/backends and full course acceptance remain open.

CI follow-up: **published `31db2d73` is green**,
[run 43562150247](https://github.com/Arman10121995/Celisca-ROS-2-Robot/actions/runs/43562150247):
25 packages built; fast 1,344 passed/44 skipped/four deselected; physics
137 passed/13 skipped; integration 314 passed/29 skipped; registry passes.
It includes the takeover/arm changes and the required tutorial Run section.
The new parking batch needs its own published result; its local checks above
remain separate.

November 14 Codex takeover: the user confirms Claude has stopped. Panda now
offers **Top / Side / Top + side**, width-checked side pinches and explicit
open/detached retreat planning. Stretch recipes select an above/side world-axis
approach distance while retaining explicit source-pad orientation. Existing
IK/OMPL, source actuation, custody and execution gates remain. The Arm column's
horizontal overflow is fixed. **22 focused geometry/widget/layout checks pass**
under Xvfb. Whole physical manipulation missions remain partial.

The inherited launch/CI changes are integrated: native MuJoCo cannot bypass
fault routing, routes are absolute/disjoint, and seed systems precede world
sensors. Thirteen launch/relay checks pass. A fresh single-IMU Gazebo fixture
repeats 30/30 samples with seed 42 and 0/30 against seed 7. The official
Humble scan/cloud converter is provisioned on SSD; an actual ROS three-ray
conversion agrees within 0.14 µm. Current file availability is 72 installed
and six unavailable algorithm IDs; this is not a method-performance count.
[Receipt, full-tier results, failures and limitations](takeover-2026-11-14.md).
Published CI at `ac906819` failed because a ROS launch test ran unsourced;
it remains required in integration. The new published revision is pending.

November 14 Claude: algorithm breadth implementation (I19/R7) is done, experimental; the fair comparisons remain V10.
- **[Simulator seeds](evidence/r7-simulator-seed-2026-11-14/README.md):** `sim_seed:=<n>` now seeds Gazebo's sensor noise. In a measured IMU world, the same seed repeated 300 of 300 noisy samples; another seed or no seed matched none. MuJoCo, PyBullet and Isaac publish exact sensors. Their seeded noise is the sensor-fault relay, which `sensor_faults:=` now starts on every backend.
- **Sensor-fault fix:** the relay script had never been installed, so `sensor_faults:=` failed at launch, on Gazebo too. Smoke runs on Gazebo and MuJoCo showed the +0.5 m scan bias.
- **[Method records](evidence/r7-method-records-2026-11-14/README.md):** the ledger now has one record per algorithm id (78) with its dispatch target, install state, tests, mathematics and a name/math check. Reading the code found:
  - **9 corrected:** for example, `laser_scan_to_pointcloud` started the reverse conversion, and the retired MAVROS stub was still selectable.
  - **8 mismatches kept, with a note:** for example, `dijkstra_planner` is the same NavFn as `navfn_planner`, and `imu_complementary_filter` is Madgwick.

November 14 Claude: [the first Go2 get-up policy](evidence/go2-get-up-2026-11-14/README.md) does **not** pass. After 1500 iterations it stood in 1 of 10 trials from collapsed poses, and it never recovers the recurring pose tilted past 90°.

November 14 Codex: Stretch now tries bounded alternate source IK configurations and shares their valid endpoints in one collision search. The synthetic native wrist case selects an alternate configuration and passes independent dense contact inspection; 43 focused checks and three builds pass. [Scope](ik-branches-2026-11-14.md). A complete loaded source-robot mission remains pending. Claude's algorithm/seed/launch work is separate.

November 14 CI follow-up: both workflows pin the documented MAVLink runtime. Two fleet/swarm tests that import rclpy now remain required in the sourced integration tier; 20 local checks pass. [Published failures and repairs](evidence/ci-mavlink-2026-11-14/README.md). Full exact-revision CI is pending.

November 14 Claude: [external source licenses (R9.1)](evidence/r91-external-sources-2026-11-14/README.md). The licenses of the source trees the lab runs are now read from their own license files. PX4 v1.16.2 is BSD-3-Clause, and 23 of its 25 submodules are identified. 36 vendor trees resolve. 7 ship no license file (BlueROV2, Husky and the model datasets); keep them local until each model's terms are recorded.

November 14 Claude: occupancy grids and sensor faults (R6.5/R6.2):
- **Free regions:** generated grids now list every free region, and `all` mode also frees closed rooms the seed cannot reach. On `nav_maze` the labelling matched the map plugin cell for cell.
- **Register reviewed grid…:** a new Worlds step and the only way a grid becomes the one Nav2 uses. It refuses grids whose files or world changed, or whose spawn isn't free.
- **Sensor-fault relay:** Gazebo launches take `sensor_faults:=<scenario>` to put seeded, repeatable noise, bias, drift, delay, dropout, occlusion and outliers on live sensor topics, never on truth. Unit-tested; no degraded mission run yet.

November 14 Claude: legged, car and asset implementation, none measured yet:
- **Legged training (R5.2/R12):** new `get_up` task (starts from collapsed poses settled in physics) and a stairs curriculum (2–18 cm rises). The rough-terrain curriculum now really reshapes the terrain; before, it changed only a number. A first Go2 get-up policy is training.
- **Cars (R5.5):** `car_parking` turns the measured heading shuffle and depth trim into a reusable park-at-heading runtime for car navigation. It has unit tests only.
- **Display-only robots (R3.6):** all 77 now show a reason derived from their own source model. The generic servo accepts unnamed vendor actuators, which adds UFactory Lite6 and Google Robot arm jogging (not yet validated).

November 14 Claude: [flipper-aware terrain policy and gait slip recovery (R10.7/R10.6)](evidence/flipper-stairs-2026-11-14/README.md) are implemented and experimental. **Automatic terrain flippers** reads the terrain ahead from the robot's own depth camera and its pitch/roll from the IMU, and sequences a step climb. Measured at a 0.18 m step, neither the policy nor fixed flippers climbs it: the 4 Nm flippers are pushed back by the hull, and the vehicle rears past the 0.6 rad tilt guard. A stronger flipper actuator is needed. Terrain gaits now pause and recover from slip or support loss instead of halting (unit-tested only).

November 14 Claude: [MuJoCo marine plant, current feedforward and volumetric AUV routes (R10.4/R10.5)](evidence/marine-mujoco-currents-2026-11-14/README.md) are implemented and experimental. `simulator:=mujoco` runs the unchanged ROV controller on ported Fortress water forces and matches Gazebo: 1.03 vs 1.07 m surge and 1.44 vs 1.50 rad yaw. A damping-based current feedforward cuts the 15 s drift in a 0.1 m/s cross current from 0.37 m to 1 cm on both simulators. AUV routes now dive or climb around obstacles and rank by time through the current; these are unit-tested only, with no AUV mission flown yet.

November 14 Claude: [distributed swarm behaviours, sensed coverage and member-loss replanning (R10.3)](evidence/swarm-distributed-2026-11-14/README.md) are implemented and experimental. A ROS2swarm port runs dispersion, attraction, aggregation and flocking per robot from its own scan. Coverage now counts cells the scans actually saw, and ground and air groups can continue without a lost member. Measured with three robots: dispersion 0.94 → 3.15 m, and coverage reached 90 % of a 6 × 6 m area after one robot's localization was stopped mid-mission. Aggregation does not pass yet, and RGB-D-off sessions blind a 90° sector of the Bumperbot lidar (keep RGB-D on). Scan bearings now include the Bumperbot's 3.14 rad lidar yaw.

November 14 Claude: [fleet shared zones, crossing conflicts and calibrated RMF energy (R10.2)](evidence/fleet-zones-energy-2026-11-14/README.md) are implemented and experimental. Single-lane passages found in every map, door sweeps and docks are reserved one robot at a time: a robot is held 1 m before a zone a peer holds, with its task suspended, not canceled. Two robots crossing the facility door at once passed natively (one held 12.4 s, closest 2.40 m) and under Open-RMF (closest 0.92 m). RMF now plans with battery drain from a drivetrain calibration (Bumperbot/Labbot 6 %/15 % held-out energy error). Recover held lift can drive the passenger out (unit tests only). Chargers and doors in other worlds remain.

November 14 Codex: native Stretch task recipes now offer position-only, keep-measured-pad and explicit world-pad RPY targets, with private source-model orientation IK and live/final angular checks. [Guide and limits](reach-orientation-2026-11-14.md). Unreachable model-specific orientations remain refused. This is implementation, not a completed loaded-object mission. Claude retains fleet/drone/import work.

November 14 CI: the preceding placement revision failed one ROS launch importer in the unsourced fast tier (1,282 passed, 42 skipped). That unchanged test now runs in the required sourced integration tier and passes locally; the exact-revision published rerun is pending. Historical green CI receipts apply to their named revisions.

November 14 Codex: Panda's Arm page now offers measured support-surface placement targets. It computes tool poses from the acknowledged grasp offset, validates object footprint fit and separately plans above/lower stages; editing and release remain explicit. [Scope and checks](support-placement-2026-11-14.md). Full physical pick/place qualification and unattended sequencing remain open. Claude retains drone/import work.

November 13 Claude: [drone moving obstacles and sensor loss (R5.11)](evidence/drone-moving-2026-11-13/README.md) are implemented and experimental. Depth-cluster Kalman tracks, predicted sweeps, removal of people's ghost trails from the map, walkway look-both-ways and overflight, evasion, and hold-then-land on camera loss. Takeoff now waits for a steady resting EKF heading and height, and restarts PX4's estimator if needed. In `aerial_moving`, runs 32 and 34 passed: goal reached, walkers no closer than 1.08 m, camera loss → hold → land. Run 33 failed before the mission on an estimator fault the gate now refuses. A second backend, PX4 with a MuJoCo plant (`px4_iris`), flew a plain takeoff, route and landing. Gazebo only for moving obstacles; repeats and reacting people remain validation.

November 13 Claude: [real-world area import (R6.8)](evidence/real-world-import-2026-11-13/README.md) is implemented. Globe → elevation, buildings, roads, trees, water, plus SUMO people and traffic, for four simulators. The people/traffic world (70 actors) now loads in Gazebo with matching support heights after two repairs: actor skin paths in the temporary world copy, and a rigged vehicle skin.

November 13 Codex: native Stretch reaches now search bounded configuration detours when the direct arm path is blocked, using the existing source controls and private collision snapshot. Fifteen focused checks include a dense native-contact detour audit; [scope and limits](stretch-search-2026-11-13.md). This adds planning implementation, not a completed loaded object mission. Claude retains drone/import work.

November 13 Codex: [Panda measured object selection and grasp-stage planning](arm-objects-2026-11-13.md) is implemented for native free boxes. The GUI generates source-width/padding candidates and sends explicit collision-aware approach/grasp/lift plans; execution stays separate. Fourteen focused checks, four package builds and installed widget smoke pass. Full new pick/place missions and other geometry/arms/backends remain open. Claude retains drone/import work.

November 13 Codex: [native hand force feedback](hand-force-2026-11-13.md) is implemented with unchanged source gains/limits and explicit GUI activation. A pinned Robotiq component fixture unloaded roughly 12 N to 5.25 N per side for a 5 N request. Forty focused/regression/tutorial checks and GUI protocol smoke pass; three packages build. This is separate from normal GUI/hand-family/lift qualification.

November 13 Codex: [Stretch local pick/place implementation](../tutorials/native-object-tasks.md) adds source-control IK, private collision planning, contact-gated grip/stow steps, GUI recipe generation, a normal free-object bench map and actual Nav2 footprint receipts. 42 focused checks, both installed-source FK/scene attachment and GUI builder smoke pass; three packages build. No completed loaded-manipulation mission is claimed. Claude retains the drone/import lane.

November 13 Codex: native Stretch mobile-task object checkpoints and carry-loss monitoring are implemented as a candidate; [scope and usage](mobile-custody-2026-11-13.md). Physical grasp/transport/release acceptance remains pending. Claude retains the aerial/import lane.
November 13 Codex continuation: payload geometry is now included in both native Stretch costmap footprint publications, with a matching/freshness transport interlock. 26 focused tests, an installed GUI smoke and three package builds pass. Publication is not a Nav2-consumption receipt; physical loaded navigation remains pending.

November 12–13 top priority myAGV Pro: complete official CAD base installed in the normal GUI. Gazebo Display control/sensing/command loss and one normal-GUI Nav2 goal are measured (arrival error 0.125 m / 2.23°). The portable roller variant drives in MuJoCo (0.238 m/s), PyBullet (0.248) and Isaac (0.247), and a PyBullet Nav2 mission passed (0.034 / 0.118 m). R14.3 myAGV Pro + myCobot Pro630: drive plus bounded six-joint arm, Stop and watchdog screens pass in all three; the GUI *Mobile arm* page passed live on PyBullet. Arm mass, speeds, efforts and mount are declared estimates; gripper, planning, pick/place, other maps and hardware remain. R14.5 (2026-11-13): robot lists mark each robot ● measured / ◐ experimental / ○ display only / ✕ unavailable with its modes, from recorded evidence ([guide](../tutorials/gui-quickstart.md#read-a-robots-status-in-the-lists)). R6.7 terrain (2026-11-13): **Worlds & mapping → Terrain** generates procedural or imported-raster terrain worlds with a regenerating manifest; support height measured within 2.1 mm on Gazebo, MuJoCo, PyBullet and Isaac ([evidence](evidence/terrain-generation-2026-11-13/README.md)). R14.4: contributor chapters 9–12 ([extending the lab](../learn/09-extending-the-lab.md)) cover adding robots, worlds and GUI controls. [Guide](../tutorials/myagv-pro.md) · [receipt](evidence/myagv-pro-2026-11-12/README.md).


November 12 source-counterpart continuation: complete MIT Light Robotics octopod installed in the normal GUI, eight-leg classification, native locomotion toggle and command autofill. One actual MuJoCo no-map screen recorded forward/reverse/turn, real joints/TF and command-loss neutral stance within source torque limits. Speed tracking remains uncalibrated; no terrain/SLAM/navigation promotion. Tracked profiles were already complete Apache-2.0 Gazebo source derivatives; their original geometry is verified, with no new runtime claim. [Guide](../tutorials/source-octopod.md) · [receipt](evidence/counterparts-2026-11-12/README.md).


November 12 latest R14.1: source RB-SUMMIT-STEEL is installed with original mechanics, contact model and limits, a Fortress friction/ROS2-control port, declared kit, actual Display holonomic control and GUI defaults. Measured forward/reverse/strafe/yaw and sensor data; publisher-loss travel 0.112 m, final speed zero. Preserve native XML prefixes and original friction frame through fixed-joint merging; expired leases reset wheel motion and retain 4WS angles. Higher-mode GUI/footprint implementation is separate from mission qualification. Continue remaining source-search decisions and license review, then R6.7. [Receipt](evidence/counterparts-2026-11-12/README.md).

November 12 latest R14.1: BlueROV2 Heavy is now a separate experimental source candidate with exact-frame conversion, native forces/watchdog, declared ENU/RGB-D kit and normal GUI Marine command autofill. One actual run measured 1.1373 m travel and 1.4250 rad yaw; source-license/third-party mesh review and broader missions remain pending. Continue Summit-XL and remaining R14.1 search rows before R6.7. [Receipt](evidence/counterparts-2026-11-12/README.md).

November 12 R14.1 continuation: complete VRX WAM-V H is installed separately with a private Fortress ABI port of upstream water equations, source-bounded thrust, normal GUI Marine controls/classification and RGB-D autofill. One clear-water run measured 1.8785 m travel and 0.7413 rad turn; no broad mission/wave/contact qualification. Continue BlueROV2, Summit-XL and remaining source-search rows before R6.7. [Receipt](evidence/counterparts-2026-11-12/README.md).

This page records what was measured. **The goals and remaining work are in one list: the
[roadmap](../../ROADMAP.md)** (implementation queue first, then validation). Remaining-work
notes in the dated entries below are history.

November 17: **R11 MOLAR done-when met.** The payload transfer passes in Gazebo on `celisca_floor_1_detailed`, the world where route A passed on 15 Nov. The box ends on the station with no drag on retract. [Receipt](evidence/r11-molar-celisca-transfer-2026-11-17/README.md).

November 18: **ANYmal walks (R3.6/R12).** robot_assets' ANYmal trains in a template built from legged_gym's published ANYmal C configuration, now including its reward weights. The first run only stood: the Go2-sized torque penalty swamped the tracking reward. The second run walks in a normal MuJoCo launch, passing both drive screens: straight, arcs, reverse, spin and stop, with weak strafing. On Isaac it drives too, except that the first phase stalled. Display-only robots go from 66 to 65. [Receipt](evidence/anymal-walk-2026-11-18/README.md).

November 18: **Go2 stairs: not passed yet.** The stairs curriculum now compares the distance walked with the distance commanded. Training reached 10 cm rises (r1 had stalled at 4.4 cm). In a normal MuJoCo launch, neither the trained nor the vendor policy climbs the 18 cm `terrain_stairs` or the new 10 cm `terrain_stairs_low`. Each stops at the first step without falling. The trained gait also keeps one front foot raised, a training issue to fix next. The new screen `scripts/screen_stairs.py` tracks contact and effort. [Receipt](evidence/go2-stairs-r2-2026-11-18/README.md).

November 18: **MOLAR transfer on Isaac.** Isaac now has MOLAR's deck belt, using PhysX surface velocity on the deck link, as Isaac's own conveyor does. The transfer passes twice there: the payload ends 0.67 m ahead on the station with no retract drag. It now passes on all four simulators. The belt direction had to be flipped from the first, failed run. [Receipt](evidence/r11-molar-isaac-belt-2026-11-18/README.md).

November 18: **MOLAR's near-obstacle goal B passes on CELISCA floor 1.** On 15 November localization drifted 0.49 m, so Nav2 saw MOLAR's footprint inside an obstacle and aborted. AMCL now updates twice as often, uses more beams and trusts odometry rotation less. The whole mission passes twice: route A within 0.08–0.12 m, goal B within 0.09 m. [Receipt](evidence/r11-molar-nav-goal-b-2026-11-18/README.md).

November 18: **TIAGo on Isaac: the block no longer tips.** Isaac now reports true link poses, and the pick-and-place trace compares the true TCP with its estimate. They agree within about 1 cm. The real cause was the route: the planner's high vias were out of TIAGo's reach, so the hand came in sideways at block height. The planner now keeps 15 mm from the object on transit legs and approaches over the top through a reachable via. Pick-and-place regressions pass on MuJoCo, PyBullet and Gazebo. On Isaac the grasp now drifts instead (1.8 cm along the closing axis), so TIAGo's fetch there is still not passed. [Receipt](evidence/r59-isaac-tiago-approach-2026-11-18/README.md).

November 18: **Three more URDF robots controllable (R3.6).** The KUKA iiwa and both Valkyrie forearm stands get lab servos derived from their own joint limits. They pass the arm screen on MuJoCo and PyBullet, with Stop and heartbeat holds. A new articulation option, `fixed_base`, fixes a mounted robot to the world when its URDF does not anchor it. The R2 family is refused: its hand joints declare placeholder limits, and the GUI now says so. Display-only robots go from 69 to 66. Two other fixes came out of this: a MuJoCo spawner crash with many-joint robots, and the arm screen's targets at a joint's own limit. [Receipt](evidence/r36-mounted-arms-2026-11-18/README.md).

November 17: **Go2 gets up.** Continued get-up training (6000 iterations) stands 29 of 30 collapsed starts (the previous policy 7 of 30). In a normal MuJoCo launch it gets up from its side in 0.5 s and from its back in 1.4 s. After 200 N and 400 N pushes flip it, it is upright again in 1.5–3.3 s. R5.2's 60 N push no longer topples it. The policy controller had safe-stopped any tilted robot; get-up policies now act at any tilt. With `legged_recovery_policy:=`, the walking policy now hands over to the get-up policy after a fall and takes back over once the robot is upright. After 200 and 400 N pushes the robot walked on 0.8–1.4 m. Stairs remain. [Receipt](evidence/go2-get-up-roll-r2-2026-11-17/README.md).

November 17: **MOLAR transfer passes on PyBullet.** The morning's failure ("the base yaws when the roller starts") came from the test, not the robot. The checker's station overlapped the extended deck's front frame, so the telescope stalled against it, and its servo shoved the base whenever it resumed. PyBullet also ignored the declared friction of static surfaces; it now applies values below 1. With the station clear of the frame, the transfer passes once each on PyBullet, MuJoCo and Gazebo. The pass rule now asks for the payload to be off the deck and at least 5 cm onto the station. [Receipt](evidence/r11-molar-transfer-station-2026-11-17/README.md).

November 17: **TIAGo fetch with Nav2.** In Nav mode, TIAGo's fetch now drives its transit legs with Nav2 and AMCL. The short 0.6 m docking moves into each table stay steered by simulator truth, because AMCL error is 0.07–0.13 m in this sparse world. Passes on MuJoCo twice (265 s, 262 s) and PyBullet once (117.5 s), with place error ≤ 0.1 mm. Three failed attempts are kept with their fixes. Measured while training loaded the CPU. [Receipt](evidence/r59-tiago-nav2-fetch-2026-11-17/README.md).

November 17: **URDF arms on Gazebo.** URDF arms without ros2_control now run the shared articulation contract on Gazebo, and Gazebo publishes loose-object truth. The URDF Panda's pick and place passes there twice (27.8 s and 30.6 s, place error 0.0 mm), so it passes on all four backends. UR5, YuMi and a raised UR10 pass the joint screen; the UR10 lying on the floor does not (its wrist swings on floor contact). The arm screen now also requires a joint to stay settled. Measured while training loaded the CPU. [Receipt](evidence/r57-gazebo-urdf-arms-2026-11-17/README.md).

November 17: **Isaac pick and place.** Loose world objects now exist on Isaac and publish truth. The URDF Panda's pick and place passes there (20.2 s, place error 0.0 mm). TIAGo's fetch drives and keeps the interlock on Isaac, but its grasp fails: the block tips or the descent stalls. Not isolated yet. [Receipt](evidence/r57-isaac-pick-place-2026-11-17/README.md).

November 17: **R3.6 lab servos for URDF arms.** UR10, UR5 and ABB YuMi are now controllable on PyBullet and MuJoCo, with declared lab servos derived from their own URDF limits. All joints move and return; Stop and heartbeat loss hold. Display-only profiles 73 → 69. [Receipt](evidence/r36-lab-servo-arms-2026-11-17/README.md).

November 17: **R13.3 vacuum camera, retrain 3 installed (implemented, experimental).** Fine-tuned on new renders weighted to pet waste and socks. At score 0.75, pet-waste false positives fall on every held-out set and pet recall rises from 54 to 60 %; cable false positives fall on two of three sets, and sock false positives on one. The learned small_house zone job passes again with 0 bumper contacts and 0.286 m minimum body clearance. [Receipt](evidence/r133-retrain3-2026-11-17/README.md).

November 17: **R5.8 native hands, normal GUI (implemented, experimental).** On MuJoCo the Robotiq 2F-85, its v4 variant and UMI each pass grasp, lift 5 cm, 3 s hold, return and supported release (grasp 11.9 / 13.0 / 0.7 N per side; held height within 0.1 mm). Fixed-mount hands lift relative to a new lab support stage. The fixture pedestal no longer touches the fingers (it had kept the Robotiq from closing). The dexterous DEX-EE does not pass: the cube tilts out of its fingertip tripod; it needs grasp synthesis. [Receipt](evidence/r58-hands-2026-11-17/README.md).

November 18: **R5.9 fetch with the grasp planned from TIAGo's head camera (implemented, experimental).** `pose_source: rgbd` (GUI Object pose → RGB-D camera) adds a look phase: the head tilts, and three agreeing `rgbd_boxes.estimate_box` fits of the world's declared box give the grasp pose; the place uses the grasp-time offset carried by the measured arm. Truth still chooses the table and judges. MuJoCo passes (estimate error 1.5 mm, 167.7 s, place height error -0.1 mm); PyBullet passes after its camera mirror learned to draw loose objects and SDF colours (5.1 mm, 142.5 s; two failed runs kept). Measured under training CPU load. [Receipt](evidence/r59-tiago-rgbd-fetch-2026-11-18/README.md).

November 19: **R10.4 lab ROV on Isaac Sim (implemented, experimental).** `marine_isaac_plant.py` runs an Isaac child with one PhysX rigid body and the shared ported water forces, behind the unchanged controller (`simulator:=isaac`). The tank probe matches the other backends: surge 1.038 m, yaw 1.452 rad, 3.2 cm drift in a 0.1 m/s current, disarm and 0.27 m sink on operator loss. The ROV now runs on all four backends. [Receipt](evidence/r104-marine-isaac-2026-11-19/README.md).

November 19: **R10.7 a 40 Nm flipper variant crosses the 0.18 m step (implemented, experimental).** `lab_tracked_strong_flippers` keeps the tracked source's hull, belts and sensors with a 10× flipper actuator. Its automatic flipper policy presses both flipper pairs during the climb. It climbs the `terrain_stairs` step face, drives along the tread and comes down the far side, 2 of 2 runs. With fixed flippers or the default climb, the same vehicle still fails. [Receipt](evidence/flipper-strong-2026-11-19/README.md).

November 19: **R5.8 DEX-EE holds a lifted box (implemented, experimental; done-when met).** A new grasp synthesis chooses three fingertip contacts for the box (the thumb against two fingers on opposite faces) and solves each finger's joints from the hand's own kinematics. In the normal GUI on MuJoCo, DEX-EE now passes grasp, 5 cm lift, 3 s hold, return and supported release, 2 of 2 runs. Every hand family now has that measured cycle. Found and fixed on the way: a support-stage jump on return, a stale Curl pose in the GUI, and a Training-tab rescan that froze the GUI for 1 s while any training ran. [Receipt](evidence/r58-dexee-synthesis-2026-11-19/README.md).

November 19: **R10.5 AUV saved-map relocalization (implemented, experimental).** In the new `marine_tank_textured` world, the Tethys AUV maps its route and saves the map. It then relocalizes on that map in a fresh launch and flies the mission from it, 2 of 2 runs (0.18 and 0.31 m from the goal). This uses the new opt-in `visual_features:=true`; Tethys mapping is otherwise geometry-only and stores no visual words. [Receipt](evidence/r105-auv-relocalization-2026-11-19/README.md).

November 19: **R10.6 saved-map goals for every multi-leg model (implemented, experimental).** The hexapod, octopod and centipede each map `nav_empty` on MuJoCo and save the map. In a fresh launch each then reaches a Nav2 goal on its own saved map, judged by independent truth: 0.09, 0.08 and 0.12 m. One of the two centipede runs stopped 0.157 m off, just outside the 0.15 m contract. [Receipt](evidence/r106-gait-saved-map-2026-11-19/README.md).

November 19: **R11 MOLAR rides the fleet lift (implemented, experimental).** MOLAR is now a shared-world fleet member. In `fleet_facility` it boards the physical lift and rides L0 → L1 → L0, 2 of 2 runs, and its floor and Nav2 map switch at both landings. The lift drive was raised from 1600 N to 4000 N, with a faster integral, to carry car plus MOLAR. The Bumperbot lift ride still passes. MOLAR then drives off the car to a Nav2 goal on L1, 2 of 2 runs (0.04–0.05 m). Remaining: a full fleet transport task. [Receipt](evidence/r11-molar-lift-2026-11-19/README.md).

November 20: **R10.7 the snake on PyBullet (implemented, experimental; navigation not passed).** The passive-wheel snake now walks, maps and saves a map on PyBullet; each wheel reports its own rolling contact there, as on MuJoCo. Its serpenoid gait had ignored the speed command, running 0.33–0.40 m/s for 0.03–0.06 m/s commands on both backends. The wave frequency now follows the command, and the cycle is calibrated, so 0.08 m/s gives 0.074 (MuJoCo) and 0.085 m/s (PyBullet). Saved-map Nav2 goals fail on both. On PyBullet the rolling odometry misses 35 % of the travel and interrupts navigation. On MuJoCo the estimate arrives 0.17–0.22 m before the robot does. [Receipt](evidence/r107-snake-pybullet-2026-11-20/README.md).

November 20: **R10.6 multi-leg saved-map goals on Gazebo and Isaac (implemented, experimental).** On Gazebo the octopod (0.069 m) and centipede (0.057 m) reach their saved-map goals. The hexapod's goal succeeds in Nav2 but is 0.157 m off by truth, just outside the 0.15 m contract. On Isaac the octopod maps `nav_empty` but runs at about 0.05× real time, so its navigation hit the 900 s workload limit 0.113 m from the goal. Gait navigation now uses a footprint around the feet instead of a circle about the URDF root (0.55 m for the hexapod, 1.09 m for the centipede). With it, the centipede and hexapod pass `nav_obstacle` from its corner spawn, where the centipede's start used to be lethal. Lidar returns from the robot's own legs, which Gazebo's GPU lidar sees, are filtered. [Receipt](evidence/r106-gait-backends-2026-11-20/README.md).

November 20: **R10.6 the hexapod turns in place about its own frame (implemented, experimental).** The source gait turned every multi-leg model about its leg centre. For the hexapod, the centre is 0.163 m from the URDF root that odometry and Nav2 use, so an in-place turn moved the robot 0.15 m per radian, on MuJoCo and PyBullet alike. The gait also clipped each leg's stride on its own, which made the feet slip against each other. Feet now follow the root frame's twist, and one stride scale applies to every leg. The turn drift falls from 0.21–0.22 m to 0.006–0.011 m. The hexapod now reaches its saved-map goal on PyBullet (0.125 m; it failed before), and the MuJoCo goals re-pass for the hexapod, octopod and centipede. Legs on the centipede's bending spine now take their position and stride direction from the spine angles. In one run, the centipede then reached its first goal in a second world (`nav_obstacle`, 0.113 m). It also maps and passes on PyBullet (0.083 m), so all three multi-leg models now have a PyBullet saved-map pass. [Receipt](evidence/r106-gait-turn-2026-11-20/README.md).

November 20: **R7 `dijkstra_planner` is its own planner (implemented, experimental).** It used to run the same NavFn plugin as `navfn_planner`. It now dispatches `robot_lab_planning::DijkstraPlanner`, rewritten as an eight-connected uniform-cost search that raises Nav2's `PlannerException` when there is no path. On the R7.6 Gazebo maze protocol it reached 15/15 goals, as NavFn did. Paired against NavFn, its time ratio was 0.994 and its path ratio 1.003. Its worst footprint clearance was 0.261 m, against NavFn's 0.030 m. [Receipt](evidence/r7-dijkstra-dispatch-2026-11-20/README.md).

November 20: **R6.5 the repo `small_house` world projects to an occupancy grid.** Its AWS RoboMaker furniture now resolves from the installed world dataset, and its grid agrees with the dataset copy of the same house (occupied-cell IoU 0.846, free-space IoU 0.949). [Receipt](evidence/r65-small-house-occupancy-2026-11-20/README.md).

November 22: **V4 G1 regression found and fixed: the walking policy's PD gains.** Commit 1c665db4 (November 11, about MOLAR) had also softened the G1 rl_sar policy's hip stiffness 200 → 80 and its leg damping 5 → 2. Restoring them brings the leg-odometry screen back to 9.15 m walked and 3.8 % drift (8–12 % before), and the G1 `nav_obstacle` mission passes 6/6 (MuJoCo 3/3, Isaac 3/3; October 3/3, 2/3). Code, the MuJoCo version and the map were ruled out first. [Round](evidence/v4-legged-nav-2026-11-22/README.md)

November 22: **V7 swarm attraction repeated: 2 of 2; flocking still disperses.** On `nav_empty` the three Bumperbots attract from a 2.5 m triangle to 0.40–0.41 m without contact, as on November 18; flocking drifted them apart to 11.1 m (7.6 m then). [Round](evidence/v7-swarm-attraction-2026-11-22/README.md)

November 22: **R14.3 Isaac F100 fetch: first bilateral closure and lift (implemented, experimental; Claude takeover).** With a 5 mm dock, a raised 25 mm open-jaw alignment and approach settle rules for the F100's coupled jaws, one Isaac run aligned to 1.05 mm, closed with both pads loaded (2.77 / 4.34 N; Codex's best was one-sided) and lifted the block 40 mm. Its carry ran out the wall-clock drive limit at about 4 % real time, so drive phases now time on the simulation clock. Most runs level off at 2–3 mm alignment, which closes one-sided; carry and place remain. [Runs](evidence/r143-pro630-f100-2026-11-20/README.md)

November 22: **V6 manipulation repeated: 13 of 13 after fixing a TIAGo regression (implemented, experimental).** The Panda places the cube through the normal GUI (MuJoCo, PyBullet, 4/4) and the upright can by script (MuJoCo, PyBullet, Gazebo), and the Shadow hand passes its GUI screen twice. The TIAGo camera-guided fetch had stopped reaching `above_object` on MuJoCo and PyBullet; a bisect over 33 commits found the November 20 IK change that steps along the exact rotation vector, which moved TIAGo onto a wrist branch it never settled into. The IK step form is now declared per arm (cross-product by default, as every arm measured before November 20; exact for the F100 profile it was developed on), convergence is always judged on the exact rotation vector, and both TIAGo fetches pass again (estimate 1.5 / 6.5 mm). [Round](evidence/v6-manipulation-2026-11-22/README.md)

November 22: **V9 Nav2 missions under seeded scan faults: 9 of 9 passed.** The Bumperbot `nav_obstacle` mission on MuJoCo, clean and with the sensor-fault relay adding 5 cm range noise plus 20 % dropout, or occluding half the scan for 30 s, reached every goal within 0.13 m on goal seeds 1–3. Resume A was 1–5 s slower under faults. A harder stratum (0.3 m range bias for 40 s; a 15 s total scan blackout) also passed 6/6 without any Nav2 recovery behaviour; the blackout cost up to 36 s and pushed one goal to 0.28 m. [Round](evidence/v9-sensor-faults-2026-11-22/README.md)

November 22: **V7 fleet lift transport repeated: 3 of 3 passed.** MOLAR (twice) and Bumperbot ride L0 → L1 → L0 in Gazebo `fleet_facility` from two Facility transport requests, with settled exits within 3 cm of November 20 and MOLAR keeping its arrival heading; each took 10–20 s longer than then. [Round](evidence/v7-fleet-transport-2026-11-22/README.md)

November 22: **V7 lab ROV on four backends, repeated: 8 of 8.** Surge within 1.5 % and yaw within 2 % of November 18–19 on Gazebo, MuJoCo, PyBullet and Isaac; the current feedforward holds within a few centimetres and every run disarms. The ported plants now hold 0.5–1.1 cm while arming (5.7–8.2 cm before; cause not identified). [Round](evidence/v7-marine-rov-2026-11-22/README.md)

November 22: **V7 Tethys AUV on four backends, repeated: 8 of 8 completed.** Cruise and the cruising turn reproduce November 19 within 0.04 m and 0.01 rad on Gazebo, MuJoCo, PyBullet and Isaac, and every run disarms. Gazebo now holds depth through the turn (rose ≤ 1.5 cm; 0.24 m on November 19); one Gazebo climb ended at the tank wall on the attitude/depth envelope. [Round](evidence/v7-marine-auv-2026-11-22/README.md)

November 22: **V7 fleet_ward repeated: 3 of 3 passed.** Bumperbot and Labbot cross the one door in opposite directions (alpha waits for the reservation each time, closest approach 1.00–1.01 m, no contacts), then dock at the far chargers in 19–20 s with modeled charge rising at 120 W, as on November 18. [Round](evidence/v7-fleet-ward-2026-11-22/README.md)

November 22: **V7 swarm aggregation repeated: the spread Bumperbots gathered in 3 of 3 runs.** The November 18 run-6 protocol (Gazebo `swarm_arena`, members 3.6–4.0 m apart, 180 s local aggregation on their own scans) brought all three within 1.5 m after 22–30 s each time; they then stayed together 33–71 % of the phase (56 % on November 18), and only one run ended all together. [Round](evidence/v7-swarm-aggregation-2026-11-22/README.md)

November 22: **V7 catamaran USV on four backends, repeated: 8 of 8.** The November 20 surge, coast, yaw, current-drift and operator-loss probe reproduces within 2 % on Gazebo, MuJoCo, PyBullet and Isaac, two runs each, and every run disarms on operator loss. [Round](evidence/v7-marine-usv-2026-11-22/README.md)

November 22: **V4 legged Nav2 missions repeated: 13 of 24 cells, with regressions in G1 and B2.** The October `nav_obstacle` mission (detour, cancel, resume, near-obstacle goal; 0.30 m by truth) on current code: A1 6/6 on MuJoCo and Isaac as before; Go2 2/3 on MuJoCo, Isaac and Gazebo (one lethal start after the cancel, two forward-arc "no path" to goal B); G1 0/3 MuJoCo and 1/3 Isaac (October 3/3, 2/3) because its estimate drifted up to 0.55 m while Nav2 reported success (its leg-odometry screen now drifts 8.7 % on MuJoCo, 3.0 % in October, and 65 % on Isaac, walking a third less ground); B2 0/3 at the default goal radius and 2/3 at the radius October's goals imply. Deliberate physics and inflation changes since October are listed; the causes are not yet bisected. [Round](evidence/v4-legged-nav-2026-11-22/README.md)

November 22: **V8 MOLAR repeats: 12 of 13 runs passed.** The payload transfer to a station passed twice each on Gazebo, MuJoCo, PyBullet and Isaac and on the CELISCA floor (payload 0.671–0.681 m ahead, no retract drag, as on November 17–18). The CELISCA Nav2 mission passed 2 of 3: route A, cancel and resume every time (≤ 0.18 m), goal B 0.04/0.08 m twice, and once aborted with its start in lethal cost, as on November 15; the end-of-route localization error does not explain it, so it is open. [Round](evidence/v8-molar-repeats-2026-11-22/README.md)

November 22: **V11 concurrent experiments: three simulators at once, after a Gazebo fix (implemented, experimental).** The October 15 protocol (Bumperbot Nav2 goals on `nav_obstacle` under the coordinator) passed again serially, in pairs and with a budget stop that halted only its own job; PyBullet now runs at real-time factor 0.87 (0.36 in October). Gazebo + MuJoCo + PyBullet together first failed on Gazebo: `enable_joystick:=false`, which the GUI experiment queue always sets, skipped the launch file that also starts `twist_mux`/`twist_relay`, so no velocity reached Gazebo's controller. Only the joystick nodes are now optional; with that, Gazebo alone and two three-way runs passed 7/7 jobs (≤ 0.087 m, ≤ 2.7°), and no process was left behind. [Round](evidence/v11-concurrency-2026-11-22/README.md)

November 22: **V10 Gazebo control comparison repeated: 6 controllers × 15/15.** PID, LQR, MPC, NMPC, feedback linearization and backstepping track A* plans on the R7.8 `nav_maze` protocol and reach every goal, as on October 13, with median times within 0.4 s. Cross-track RMS is 3–14 % higher than October (5.96–6.79 cm); the offline laws are numerically unchanged, so the rise is in the Gazebo loop and is not yet separated. [Round](evidence/v10-control-comparison-2026-11-22/README.md)

November 22: **V10 offline R7 benchmarks repeated: accuracy identical to October.** Perception (R7.2), localization (R7.3), state estimation (R7.4), fusion (R7.5) and control (R7.8) re-ran with October's settings at b803693; every accuracy value matches, compute times differ within −13 % to +20 %. On a quieter host the nonlinear MPC missed no 20 ms deadline (2 in October). [Round](evidence/v10-offline-benchmarks-2026-11-22/README.md)

November 22: **V10 global and local planner comparisons at one revision: 145 of 150 goals.** On the R7.6/R7.7 Gazebo `nav_maze` protocol (Bumperbot, seeds 11–53, the same 15 goals), A*, Dijkstra and PRM reached 15/15, RRT and RRT* 14/15 (no path found); robot_lab Regulated Pure Pursuit and Follow-the-Gap, Nav2 Regulated Pure Pursuit and MPPI 15/15, DWB 14/15 (the goal it also missed in October). MPPI was 7/15 in October; it now reaches every goal only with its Arrival fallback (the Nav2 Regulated Pure Pursuit plugin), which finished 11 goals after 12 progress aborts, at 2.6× the robot_lab RPP's time and slower than the fallback's October 16 measurement (33 s median, now 74.8 s; not yet explained). Four sampled-planner goals passed within one map cell of a wall. [Round](evidence/v10-planner-comparisons-2026-11-22/README.md)

November 22: **V7 multi-leg and tracked repeats: 14 of 14 passed.** The hexapod, octopod and centipede reach saved-map goals on MuJoCo `nav_obstacle` and PyBullet `nav_empty` (0.10–0.15 m), and the ported tracked vehicle passes its Nav2 route (≤ 0.06 m, ≤ 3°) and command loss twice on each of MuJoCo and PyBullet. [Round](evidence/v7-mobile-families-2026-11-22/README.md)

November 22: **V1 MuJoCo office rooms job: reproducible freeze.** With the docking fix, MuJoCo spot and keep-out pass again, but the rooms job froze three more times, always near x = 9.13 in the kitchen, with static flex culling on or off. Its truth stays still while the freeing manoeuvres command motion; the MuJoCo scene jams it there. Open. [Round](evidence/v1-vacuum-backends-2026-11-21/README.md)

November 22: **V5 PX4 manual flight in 7 of 8 installed worlds.** The normal Drone page flies the X500 (check, Takeoff, seven directions, altitude, Stop, publisher loss, Land) in aerial_course, aerial_indoor, nav_maze, nav_warehouse, celisca_floor_1, outdoor_terrain and small_house (ceiling-limited 2.04 m climb); on November 5 none flew. Fixed on the way: the Drone page now keeps a refused takeoff check's reply; outdoor_terrain launches under its canonical map name; PX4's Gazebo and the takeoff scene find the shared AWS furniture models. terrain_heightfield was refused at takeoff: its spawn lies 1.45 m under the heightmap and PX4's Gazebo did not collide with it. 354 measured matrix cells. [Round](evidence/v5-px4-worlds-2026-11-21/README.md)

November 22: **V5 drone flight past moving people, repeated: 3 of 3 passed.** The November 13 R5.11 protocol on current code: goal reached, walkers no closer than 1.65 m, camera loss → hold in under 2 s → land. Every run held at both walkways and flew over; replanning and evasion were not exercised. [Round](evidence/v5-drone-moving-2026-11-22/README.md)

November 22: **V1 vacuum docking retries a missed entry (implemented, experimental).** The dock entry ended on a 1.2 rad bearing error and logged Docked wherever the robot was. It now waits for the align spin to stop, backs off and aligns again after a miss of more than 0.06 m (3 times), then reports Could not dock. The three PyBullet office jobs now pass (docked 0.03–0.04 m from the dock by truth, two after one retry); the V1 round is 8 of 9. [Round](evidence/v1-vacuum-backends-2026-11-21/README.md)

November 21: **V1 vacuum jobs on three more backends: 5 of 9 passed.** The office rooms, spot and keep-out jobs pass 3 of 3 on Isaac and 2 of 3 on MuJoCo, where the rooms job got stuck. They fail 3 of 3 on PyBullet: the robot cleans fully but docks 0.14–0.18 m to the side, where the keep-out job passed on November 10. Floor friction and sub-ground meshes are ruled out as the cause. Six new matrix cells (348). [Round](evidence/v1-vacuum-backends-2026-11-21/README.md).

November 21: **V3 4WS/mecanum repeat: 20 of 20 passed.** `four_wheel_steer_car` in its ackermann, in-phase, crab and pivot patterns and `mecanum_car` run the `nav_obstacle` mission on all four backends, within 0.12 m and 4° of truth. The October first run had passed 13 of 20. [Round](evidence/v3-4ws-matrix-2026-11-21/README.md).

November 21: **V3 car repeat: 11 of 12 passed.** The Ackermann, rear-steer and anti-Ackermann cars run the `nav_obstacle` mission on the four backends with the October car protocol (heading not checked). Isaac Ackermann aborted its near-obstacle goal. A first attempt with the default heading check failed all 12 on heading alone; it is kept but not indexed. [Round](evidence/v3-car-matrix-2026-11-21/README.md).

November 21: **V2/V11 navigation repeat: 16 of 16 passed.** Bumperbot and Labbot run the detour, cancel, resume and near-obstacle mission on MuJoCo, PyBullet, Gazebo and Isaac, in `nav_obstacle` and `nav_maze`, judged by truth. The support matrix now has 342 measured cells. [Round](evidence/v2-nav-matrix-2026-11-21/README.md).

November 21: **R10.7 the amphibious rover on MuJoCo and PyBullet (implemented, experimental).** `lab_amphibious` runs its unchanged controller, simulated sensors and shore navigation on both, through a port of its Gazebo drive plugin and buoyancy. The shore round trip (bank → water → bank) passes 3 of 3 on each backend, ending 0.07–0.11 m from its goals (Gazebo 2 of 2, 0.09–0.11 m). The first port applied buoyancy at each shape's centre. That made the hull rear and bounce where the ramp leaves the water, and only 1 of 8 such runs passed; lift now acts at the centroid of the submerged volume. PyBullet water worlds no longer get a ground plane at the water surface. [Receipt](evidence/r107-amphibious-backends-2026-11-21/README.md).

November 21: **R10.7 the tracked vehicle on MuJoCo and PyBullet (implemented, experimental).** `lab_tracked` with fixed flippers now runs on both through the normal launch. A shared contact-force law drives the source's own belts and sprockets: each track contact is pushed towards its belt's speed, within friction bounds. It turns in place within 0.001 rad of its odometry with under 0.5 mm of drift, and stops within 0.06 m when its command owner freezes. It maps `nav_obstacle` with 100 % of occupied cells within 0.1 m of the installed map (Gazebo 98.9 %). It reaches the obstacle-route Nav2 goal 2 of 2 times on each backend (0.011–0.034 m; Gazebo 0.039 m). A first MuJoCo run failed on heading before two fixes and is kept. Later the same day the flipper servos were ported too. With the same automatic flipper policy as on Gazebo, the 40 Nm vehicle crosses the 0.18 m step, climbs the five-step flight to its ledge stop, and goes up and over it, on both backends. As on Gazebo, fixed flippers rear up and the 4 Nm flippers are back-driven. One MuJoCo flight run diverged before a servo-mass cap and is kept. On the wide step the vehicle passes at 15° and 30° off square. At 45° it is deflected along the face on both new backends and does not climb, although Gazebo climbs there. [Receipt](evidence/r107-tracks-backends-2026-11-21/README.md).

November 20: **R10.7 the catamaran USV on all four simulators (implemented, experimental).** The self-made `lab_usv` now runs its unchanged surface controller on the ported MuJoCo, PyBullet and Isaac water plants. In the backend probe it surges 1.87–1.88 m (Gazebo 1.89 m), turns 0.83–0.85 rad (0.88), drifts 0.88–0.90 m in a current (0.85), and disarms on operator loss. Mapping and sensors stay Gazebo-only, as for the ROV. [Receipt](evidence/r107-usv-backends-2026-11-20/README.md).

November 20: **R10.4 the Tethys turn gap is identified.** The ported Tethys plant turns about 30 % less than Gazebo in the probe turn. Fortress 6.18's hydrodynamics code shows why: Gazebo applies the model's added-mass values with the opposite sign to the textbook (Fossen) form. That leaves Gazebo's hull with about a sixth of its sway mass and a fifth of its yaw inertia. Steady turn rates agree (0.045 vs 0.050 rad/s); Gazebo just spins up faster. The port stays physically consistent. A diagnostic mode that copies Gazebo's sign goes numerically unstable on MuJoCo. [Receipt](evidence/r104-tethys-turn-identification-2026-11-20/README.md).

November 20: **R10.6 saved-map goals on PyBullet.** The octopod maps `nav_empty` on PyBullet, saves the map, and reaches a Nav2 goal on it in a fresh launch, 0.091 m from the goal by truth. It is the first multi-leg saved-map goal on a second backend. The hexapod does not pass: its in-place turn drifts backward on PyBullet. The centipede walks too slowly there to finish mapping. [Receipt](evidence/r106-gait-saved-map-pybullet-2026-11-20/README.md).

November 20: **R10.5 geometry-only AUV relocalization (implemented, experimental).** Tethys now relocalizes on a saved map built in its default geometry-only mode and flies the mission from it, 2 of 2 runs in the textured tank (0.084 and 0.092 m from the goal). RTAB-Map's default start pose was the end of the mapping run. Localization now starts at the map origin, which is valid because the estimator and the mapping run both start at the spawn; ICP on the panels' boxes then confirms the pose. The plain tank, with only the seabed in view, still does not localize. [Receipt](evidence/r105-auv-geometry-reloc-2026-11-20/README.md).

November 20: **R10.6 saved-map goals in a second world.** In `nav_obstacle` on MuJoCo, each multi-leg model maps the world, saves the map, and in a fresh launch walks to a Nav2 goal on it. From the open spawn the hexapod (0.128 m) and octopod (0.099 m) pass, and the octopod also passes from the world's corner spawn (0.105 m). The centipede does not pass: at the corner its long body starts inside the obstacle's no-go margin, and in the open it stops 0.17 rad off heading. [Receipt](evidence/r106-gait-saved-map-obstacle-2026-11-20/README.md).

November 20: **R10.7 angled step approaches (implemented, experimental).** On a new wide 0.18 m step, the 40 Nm flipper vehicle climbs a face it meets 15°, 30° or 45° off square. At 15° it also comes down the far edge, 2 of 2 runs. Descending at 30° or 45° rolls past the 0.35 rad hold, and the vehicle stops tilted on the edge; those failures are kept. The edge reading now measures the floor beyond an edge out to 2 m, so a plain curb no longer reads as a ledge. The up-and-over, ledge and single-step courses re-pass. [Receipt](evidence/r107-tracked-angled-2026-11-20/README.md).

November 20: **R10.7 tracked vehicle up and over a flight (implemented, experimental).** In a new `terrain_stairs_over` world (five 0.18 m steps up, a 1.1 m top tread, five down), the 40 Nm flipper vehicle climbs to 0.9 m and descends to the floor under its automatic flippers, 2 of 2 runs (about 97 s). The flipper logic now reads the next step's depth, not the whole flight below. It also remembers a measured step for 3 s when the tread below leaves the camera's view at the edge. The single-step course and the flight's ledge stop still pass. One run stalled on the first riser while the host was loaded; it is kept. [Receipt](evidence/r107-tracked-over-2026-11-20/README.md).

November 20: **R10.7 tracked vehicle climbs a five-step flight (implemented, experimental).** In a new `terrain_stairs_flight` (the arena's flight with a run-up), the 40 Nm flipper variant climbs all five 0.18 m risers to 0.9 m under its automatic flippers, 3 of 3 runs. Two policy changes made this work. A climb now ends on a level tread even with the next riser in view; it had stayed propped on its flippers. A new ledge guard stops forward drive before an unseen or deeper-than-0.3 m drop; two runs drove off the flight's 0.9 m end and flipped before it was added. The 11-19 single-step course still passes. [Receipt](evidence/r107-tracked-flight-2026-11-20/README.md).

November 20: **R10.6 push-recovery mission (implemented, experimental).** The gait launch can now push the robot's base (MuJoCo force pulse, off by default). Sideways pushes of 60–100 N for 0.3 s knock the walking octopod's feet off support. The bounded recovery then pauses it in stance, resumes at half speed after 1.3–1.6 s and finishes the walk: 4 of 4 times the support check tripped. Pushes up to 30 N, and one 60 N run, did not trip it. [Receipt](evidence/r106-gait-push-2026-11-20/README.md).

November 20: **R10.5 long AUV routes (implemented, experimental).** The 6.5 m Tethys route that diverged on 11-19 failed from its controller, not its estimate. Three things fed the hull's unstable sway and pitch: the heading command chased measured sideslip, depth had a second integral loop, and the line-of-sight lookahead was 1 m. With those fixed, and in a new 60 × 40 m open-water bay, Tethys flies 20 m (2 of 2, 0.18 m from the goal), a curved 23 m route (0.14 m) and a 43 m two-leg mission (0.10 m) from its IMU/pressure/DVL estimate on Gazebo. The tank routes now end 0.05–0.08 m from the goal. [Receipt](evidence/r105-auv-long-route-2026-11-20/README.md).

November 20: **R5.8 Shadow Hand with coupled tendons (implemented, experimental).** The Menagerie Shadow Hand E3M5 is a new native hand. Each finger's J1 and J2 joints share one tendon servo. The tripod synthesis plans a press that keeps those coupled joints balanced within the fingertip friction, and carries the box's weight on the compliant servos. In the normal GUI on MuJoCo it passes grasp, lift (45–46 mm), 3 s hold, return and supported release, 2 of 2 runs. [Receipt](evidence/r58-shadow-hand-2026-11-20/README.md).

November 20: **R5.8 Wonik Allegro hand (implemented, experimental).** The Menagerie Allegro right hand is a new native hand with its sixteen authored position servos. The tripod grasp synthesis now serves reviewed hands. For Allegro it plans fingertip presses along the face normal from the hand's own Jacobian, since its weak servos could not hold the box otherwise. In the normal GUI on MuJoCo it passes grasp, 5 cm lift, 3 s hold, return and supported release, 2 of 2 runs (2.1–2.6 N per side). The DEX-EE GUI cycle still passes. [Receipt](evidence/r58-allegro-2026-11-20/README.md).

November 20: **R11 MOLAR completes the fleet lift transport (implemented, experimental).** The operator sends only two Facility transport requests. The infrastructure then drives MOLAR through the Nav2 approach, the landing gate, boarding, the ride, the floor and map switch and a settled exit, L0 → L1 → L0, 2 of 2 runs (183 and 189 s) on Gazebo `fleet_facility`. The world's transport goals can now be replaced per robot model, with separate exit goals. MOLAR's goals keep the heading it arrives with, so it turns only at route starts. Two failed runs are kept: a stop short of the closed gate, and a 180° turn in the car. The Bumperbot transport still passes (174 s). [Receipt](evidence/r11-molar-transport-2026-11-20/README.md).

November 19: **R10.6 slip mission: the recovery was not exercised.** In the new `gait_slip_patch` world the octopod walks across an icy plate (friction 0.05) at its top speed with no measured slip. Plates tilted enough to beat that friction are outside the gait's 2 cm terrain envelope, so it stops before them. A MuJoCo contact-priority fix was needed for the plate's own friction to apply. The slip recovery stays unit-tested only. [Receipt](evidence/r106-gait-slip-2026-11-19/README.md).

November 19: **V6 repeats.** Second runs pass for the TIAGo RGB-D fetch (MuJoCo 167.9 s, estimate error 1.5 mm; PyBullet 143.3 s, 3.2 mm) and the URDF Panda cylinder pick and place (MuJoCo 32.5 s, PyBullet 24.0 s). [Fetch](evidence/r59-tiago-rgbd-fetch-2026-11-18/README.md) · [cylinder](evidence/r57-cylinder-pick-place-2026-11-18/README.md).

November 19: **R10.5 AUV mission flown from its sensor estimate (implemented, experimental).** On Gazebo the existing pipeline (IMU/pressure/DVL estimator, RTAB-Map, estimated-pose mission controller) planned and flew a 3.5 m route at 3 m depth; it braked and settled 0.20 m from the goal by truth, with the estimate within 0.13 m. A 6.5 m route diverged after 3 m and a 1.5 m-deep start was refused by the depth clearance (both kept). Relocalizing on the saved map failed in the featureless tank (no visual features; ICP rejected for low structure). [Receipt](evidence/r105-auv-estimated-mission-2026-11-19/README.md).

November 19: **R10.4 Tethys AUV on MuJoCo (implemented, experimental).** `marine_tethys_plant.py` ports the source buoyancy, hydrodynamics, velocity-controlled thruster, fin joint servos and Fortress LiftDrag behind the unchanged AUV controller (`auv_simulator.launch.py simulator:=mujoco`). Same probe as Gazebo: cruise 2.43 vs 2.45 m in 10 s; a cruising turn 0.86 vs 1.19 rad, rising 0.32 vs 0.24 m; operator loss disarms. The added-mass Coriolis term is off by default: Fossen's sign made pitch diverge, the opposite turned the wrong way. The same wrench on PyBullet and Isaac (`simulator:=pybullet|isaac`): cruise 2.42 / 2.43 m; the turn reaches 0.51 / 0.49 rad. [Receipt](evidence/r104-tethys-mujoco-2026-11-19/README.md).

November 19: **R5.2 Go2 stairs r6 (height scan + riser starts) not passed.** Its training curriculum stalled at the 10 cm level. On the 10 cm stairs it walks to the first riser and keeps stepping (base up to 8.5 cm) without climbing; on flat ground it walks 5.72 m in 15 s. The stairs work is time-boxed again. [Receipt](evidence/go2-stairs-r2-2026-11-18/README.md).

November 19: **R5.2 Go2 stairs r5 (height scan) not passed.** The deployed MuJoCo scan read 1000 m at points under the robot (re-cast restarted inside the trunk), so the policy stood still; fixed with a test. r5 then walks 5.97 m on flat ground and keeps stepping at the 10 cm riser (base rises 7 cm) without climbing; it trained to 10 cm only. r6 (riser starts) is training. [Receipt](evidence/go2-stairs-r2-2026-11-18/README.md).

November 18: **R5.7 pick and place of an upright cylinder (implemented, experimental).** The planner grips a cylinder across its diameter (`Box.shape`, four wrist yaws); the executor reads loose cylinders from the world. URDF Panda on the new `arm_pick_place_can` (50 × 90 mm, 60 g can) passes on MuJoCo (28.8 s), PyBullet (24.0 s) and Gazebo (25.2 s), placed upright within 0.1 mm of the support top. MuJoCo's fingers stop 4.7 mm inside the can's radius (mesh/cylinder contact). [Receipt](evidence/r57-cylinder-pick-place-2026-11-18/README.md).

November 18: **R10.4 lab ROV on PyBullet (implemented, experimental).** The ported Fortress water and thruster wrench is now engine-neutral; `marine_pybullet_plant.py` integrates it in Bullet behind the unchanged controller (`simulator:=pybullet`). The tank probe: surge 1.041 m, yaw 1.439 rad, 3.5 cm drift in a 0.1 m/s current, disarm and 0.23 m sink on operator loss (MuJoCo 1.030 m, 1.437 rad, 0.9 cm). The MuJoCo plant read its spawn yaw in degrees; fixed (measured lab_rov runs spawned at yaw 0). [Receipt](evidence/r104-marine-pybullet-2026-11-18/README.md).

November 18: **R10.3 distributed aggregation gathers (implemented, experimental).** Members had frozen against walls (the fleet scan guard stops a forward command inside its stopping corridor, short of the ROS2swarm protection layer) and against peers their lidar cannot see. Behaviours now turn in place short of the corridor; a member held by the separation guard turns away from the nearest peer. New 5 × 5 m `swarm_arena`: three Bumperbots starting 3.6–4.0 m apart gather (mean 3.9 → 1.0 m, all within 1.5 m from 21.9 s and for 56 % of 180 s, closest pair 0.39 m). Mixed Bumperbot/Labbot groups reach 15 % (a Labbot cannot see a Bumperbot). Attraction gathers three Bumperbots in the open (2.5 → 0.39 m in about 7 s); flocking does not flock (alignment about chance) and is time-boxed. Earlier runs kept. [Receipt](evidence/r103-swarm-aggregation-2026-11-18/README.md).

November 18: **R10.2 doors, chargers and energy without a lift (implemented, experimental).** The fleet infrastructure node no longer requires a lift (one floor without it; lift footprint and door path zones are configuration). New world `fleet_ward`: two rooms, one physical sliding door, two chargers. Bumperbot and Labbot cross the door at once (the door reservation holds one; closest approach 1.05 m, no contact), then dock (21.6 s) and charge (modeled fraction 0.7988 → 0.8047 in 10 s). Energy certificates re-bound after the November 17 gz_ros2_control upgrade (new readback case passes). Run 1 (old certificates) and run 2 (probe verdict bug) kept. [Receipt](evidence/r102-fleet-ward-2026-11-18/README.md).

November 18: **R3.6 Kinova Jaco 2 controllable with lab servos (implemented, experimental).** Continuous joints with a source-declared range (±2π) are now position channels, and joints whose range excludes 0 spawn at their home. MuJoCo arm screen passes (worst steady error 0.028 rad; Stop and heartbeat hold); on PyBullet joint 4 overshoots (0.082 rad steady error). Display-only profiles 65 → 64. [Receipt](evidence/r36-kinova-2026-11-18/README.md).

November 18: **R5.2 Go2 stairs r4 not passed.** Riser-start episodes (30 %) reached curriculum level 0.4; the policy stops 0.45 m short of the first 10 cm step. All four stairs policies are blind; a height-scan observation is next. [Receipt](evidence/go2-stairs-r2-2026-11-18/README.md).

November 17: **R5.9 TIAGo fetch on MuJoCo and PyBullet (implemented, experimental).** From the normal GUI, TIAGo drives to a table, picks a 40 x 40 x 150 mm block, carries it about 2.3 m and places it on a second table: MuJoCo 108.9 s, PyBullet 104.6 s, one GUI and one script run each, judged by simulator truth with a 2 Hz stability trace (carry drift 5.5 / 17.1 mm; place height error -0.1 / 0.0 mm). Base and arm never moved together: an outside drive command during arm motion moved the base at most 1 mm, and an arm target sent during the carry was rejected. Drives are truth-steered straight legs (no Nav2); Isaac, perception and repeats remain. [Guide](../tutorials/urdf-arm-pick-place.md#fetch-with-tiago-mobile-manipulation) · [receipt](evidence/r59-tiago-fetch-2026-11-17/README.md).

November 17: **R5.7 URDF-arm pick and place on PyBullet and MuJoCo (implemented, experimental).** The URDF Franka Panda picks a loose 40 mm cube from one table and places it on another from the normal GUI arm page: PyBullet 22.2 s and MuJoCo 20.5 s, one run each, judged by simulator truth (grasp, unsupported lift hold, rest on the support). Script runs also pass on both. Fixed-base URDFs are now welded on MuJoCo/Isaac, the second finger is coupled mechanically, and loose world objects are published on `/simulation/free_bodies`. Gazebo and Isaac pick and place, other arms and repeats remain. [Guide](../tutorials/urdf-arm-pick-place.md) · [receipt](evidence/r57-urdf-arm-pick-place-2026-11-17/README.md).

November 17: **Go2 get-up with roll-over shaping: not passed.** `get_up_roll` (potential-based
roll-over reward) stands 2 of 10 collapsed starts (first get-up: 1 of 10). The other 8 end in the
same side-lying pose. [Receipt](evidence/go2-get-up-roll-2026-11-17/README.md).

November 15: **R11 MOLAR Nav2 on CELISCA floor 1 (Gazebo), first run.** Route A (9.6 m, multi-turn)
succeeds within 0.18 m and 11.8°, and cancel/resume pass. The near-obstacle goal B fails (localization
drift 0.49 m). Fixes: MOLAR's own controllers and an odometry relay in Gazebo nav modes, `lidar_2d`, a
±105° front scan (the 360° scan hit its own body) and a 0.49 m goal-selection radius.
[Receipt](evidence/r11-molar-nav-2026-11-15/README.md).

November 15: **R11 MOLAR payload transfer measured (implemented, experimental).** Through the
normal articulation interface, the deck lifts, extends, and its belt carries a 0.5 kg box onto a
station at the deck end: Gazebo 3/3 and MuJoCo 4/4 on `nav_empty`. Fixes: Gazebo TrackController
needs the private DART plugin (now selected automatically) and moves top-resting bodies opposite to
its command; the MuJoCo spawner took a loose world body for the robot; the MuJoCo belt's zero-mu
deck contact was unstable (now condim 1). [Receipt](evidence/r11-molar-transfer-2026-11-15/README.md).

November 15: **R12 Go2W strafe measured.** The new wheel gains raise the vendor Go2W strafe from
0.206 to 0.248 m/s in MuJoCo. A `wheeled_walk` task with robot_lab's Go2W weights trains
`go2w_walk_r2`: strafe 0.116 m/s in MuJoCo and 0.271 m/s in Isaac (r1: 0.006), and it reverses in
MuJoCo. One screen per cell. [Receipt](evidence/r12-go2w-strafe-2026-11-15/README.md).
BHL (R5.3): trainer contract, BHL-order export (`bhl_policy_dir:=`), the upstream `humanoid_walk`
rewards and a warm start from the vendored actor are implemented. Four CPU runs did **not pass**:
from scratch the policy stands without stepping, and warm starts degrade at the first actor
updates. [Receipt](evidence/r53-bhl-training-2026-11-15/README.md).

November 15: **R13.3 learned camera, implemented, experimental.** A multi-map retrain (1050
Gazebo fixture views over three maps, with empty background views) reaches held-out mAP@0.5 0.800
and is the installed `auto` checkpoint, score 0.75. Through the deployed loader, d1 cable improves
from 1/13 to 8/13 and shoe false positives from 22 to 0. Sock false positives remain (10–16 per
held-out set). One learned-camera Gazebo zone job in the small_house object world: `completed`,
`cleaning_screen` pass, 88.3 %, 0 bumper contacts, body ≥ 0.232 m from every object by truth.
One run on a training map. [Receipt](evidence/r133-camera-detector-2026-11-15/README.md).

November 12: **initial R13.3 camera implementation complete**, including a trained experimental
checkpoint on SSD and GUI/CLI autofill. Actual Gazebo fixture rendering produced 96 views in 74.239 s;
eight CPU epochs measured held-out mAP@0.5 0.564. Deployed recognition remains weak for cables
(1/13 matches at score 0.4) and has shoe false positives; no learned-camera robot mission is qualified.
[Model receipt](evidence/vacuum-camera-model-2026-11-12/README.md). Continue the next implementation
item, R14.1. The CI repair passes all required gates at `ecaaa133`, run 43155923238.

November 11 CI review: the recent CI failures occurred in ROS setup while the hosted runner
upgraded Firefox through an unreachable Snap store. Both workflows now hold its preinstalled
version during setup; exact published-run verification remains pending. All required project
checks remain enabled. [Receipt](evidence/ci-firefox-2026-11-11/README.md).

November 11 camera continuation (R13.3): the learned-detector executable and GUI Setup selection,
RGB/depth pairing, Objects snapshot gallery, disjoint training/validation split and independent
swept-body clearance gate are implemented. 105 focused vacuum/support checks and 13 GUI checks pass;
three packages build. An actual installed ROS transport diagnostic received a timestamped crop from
explicitly synthetic frames. **No trained checkpoint or new learned-detector robot mission is claimed.**
See [receipt](evidence/vacuum-camera-2026-11-11/README.md) and [guide](../tutorials/vacuum-camera.md).
The user resumed work; the current implementation queue supersedes the historical November 3 stop.

November 10:
- **Robot vacuum** (R13, OOMWOO-class `oomwoo`, small_house): all
  recorded cleaning jobs pass `cleaning_screen`:
  - office 95.4 %;
  - keep-out zone 99.6 % with no body entry or wall crossing;
  - spot beside furniture 90.7 %;
  - hidden low box 97.5 %, found by the LiDAR stall detector;
  - bedroom with 10 recharge stops 98.4 %;
  - MuJoCo keep-out zone 99.6 %;
  - whole home 96.3 % (141.6 m², 77 min, one auto-empty stop).

  - mapping run on a live SLAM map: 6 rooms, after two fixed failures.

  Every run docked within 0.051 m by truth
  ([evidence](evidence/vacuum-2026-11/README.md)).
- **Robot vacuum, later on November 10** (same evidence):
  - **Gazebo bumper** works (world-level Contact system): the hidden-box run bumps 4 times (97.0 %).
  - **Live GUI session** through the real Vacuum tab: an office picked on the room map, paused (truth still
    for 5 s) and resumed, 90.2 %; a zone with a no-go box and a wall drawn with the map tools, 99.5 %.
  - **PyBullet** 97.9 % and **Isaac** 99.3 % on the keep-out zone.
  - **Repeats:** office 95.4 / 94.4 / 95.0 %, keep-out zone 99.6 / 99.4 / 99.4 %, spot 90.7 / 91.2 / 90.2 %.
  - **New features:**
    - vacuum + mop with a rug as a carpet: 99.4 %, the mop never on the rug;
    - carpet boost: 99.7 %;
    - camera floor objects (cable, sock, shoe, pet mess; ideal segmentation detector): all recognised,
      0 contacts after a fix, 86.2 %.
  - **Second building** (`celisca_floor_1_furniture`): **fails** in five runs. Each failure led to a fix:
    another session's `/clock` on the shared domain; self-walling bump marks; wedging under furniture;
    no headless error report; a drifted estimate in a closed map pocket. A rerun with all fixes is queued.
- **Roadmap:** restructured into one goal list with an implementation queue and per-task how-to
  ([ROADMAP](../../ROADMAP.md)); open-source counterparts for self-made robots are task R14.1.
- **Docs:** [Learn Robot Lab from zero](../learn/README.md), an illustrated
  beginner course:
  - 8 chapters, 46 diagrams and 21 generated figures/animations;
  - visual sections in the algorithm tutorials;
  - the GUI's **Docs & tutorials** library shows it structured, with
    figures, animations and rendered diagrams.
- **Fix:** `sensor_fusion.ComplementaryImu` integrated the wrong gyro axes
  (found while drawing its figure); fixed and tested.

November 9 (recorded from the November 5 queues):
- **Car course** (R5.5, round 62): the heading shuffle plus a straight
  depth trim passes the full course in 10 of 12 cells, parking within
  0.003-0.079 m. Gazebo rear-steer and Isaac anti-Ackermann abort in the
  slalom (RPP collision-ahead). Round 59 without the trim: 5 of 15.
- **Go2 training** (R12):
  - `go2_walk_r3` (20 ms actuation delay) passes the drive screen in
    MuJoCo, Gazebo and Isaac; in Isaac it reaches 0.319 of 0.4 m/s.
  - First runs: `go2w_walk_r1` passes in MuJoCo; `g1_walk_r1` fails (no
    command tracking).
  - `go2_rough_r1` walks on flat floors but not on the heightfield.
  - Isaac navigation with `go2_walk_r2` reaches every goal, but only 1 of
    3 seeds lands within the matrix's 0.25 m.
- **Support matrix:** 687 reports, 310 cells, 298 passed and 11 failed
  ([matrix](evidence/support-matrix-2026-11-09/README.md)). On November 10:
  697 reports, 319 cells, 307 passed
  ([matrix](evidence/support-matrix-2026-11-10/README.md)).
- **PX4 manual-flight GUI runs in 8 worlds:** none ran a flight.
  - aerial_course and aerial_indoor never armed: the qualification script
    skipped the takeoff clearance check the gate requires (fixed in
    1cb48d45).
  - The other six never started: the queue gave them ROS domains 233–238,
    beyond CycloneDDS's port range (a queue error, not a product
    failure).
  - The re-run of aerial_course (domain 121) passes `flight_manual_screen`:
    clearance clear with a 3.0 m rise, climb 2.95 m. The other seven worlds
    still need re-running.
- **Robot-vacuum cleaning system** (OOMWOO-class, new R13): implemented
  and experimental ([guide](../tutorials/robot-vacuum.md),
  [continuation](vacuum-continuation-2026-11-09.md)); Gazebo runs in
  progress.

November 5 GUI redesign:
- **Header:** a live session indicator (idle, or running with robot,
  world, simulator and elapsed time) replaces the repeated page title.
- **Sidebar:** icons and Ctrl+1-9 shortcuts.
- **Launch page:** labelled Category/Type filters, title-case sections and
  a plain-words review card with a primary Launch button.
- **Theme:** flat tabs, hairline frames and slim scrollbars.
- **Pages:** Tests and Cleaning missions rebuilt as numbered cards.
- **World registry:** `car_course` is now registered, so the GUI can
  select it.
- [Guide](../tutorials/gui-quickstart.md). This is UI work; robot
  qualification is unchanged.

November 5 (recorded from the October 29 rounds):
- **Car course** (R5.5, round 58): the parking heading shuffle passes the
  full course in 8 of 12 cells, up from 3. All three Gazebo cars now abort
  in the slalom.
- **Go2 training** (R12): `go2_walk_r2` passes the drive screen in MuJoCo,
  Gazebo and Isaac. Navigation with a trained policy passes 1 of 3 seeds
  in MuJoCo and 0 of 3 in Isaac.
- **Support matrix:** 647 reports, 299 cells, 289 passed and 9 failed
  ([matrix](evidence/support-matrix-2026-11-05/README.md)).

**Session stopped at the user's request on November 3.** Work is committed; the owned fleet trial was stopped and cleaned up. Trial 12's interruption is preserved separately from mission failures and successful cases. Resume with a fresh full floor/parking run after the user asks to continue; full platform acceptance remains partial.

November 3: [curved AUV routes, low-relief source gait/backend adapters and concurrent fleet missions](curves-terrain-concurrency-2026-11-03.md) are implemented. Actual scoped tank-curve, octopod terrain and overlapping settled Nav2 results are in the [receipt](evidence/curves-terrain-concurrency-2026-11-03/README.md). Broader per-model/backend and multi-member floor/parking acceptance remains partial. The native GUI controls, resolver profiles, command autofill and interactive architecture/tutorial links reflect these workflows.

Latest workflow continuation from `8b958e97`: bounded multi-member lift queues/round trips, durable SDK lift ownership, explicit interlocked recovery, generation-safe marine replanning and native aerial formation itineraries. Actual empty-car Stop/recovery passed in 35.949 s and a one-command two-stop Bumperbot floor round-trip in 324.259 s. Occupied recovery, concurrent members and new route-flight qualification remain pending. [Delivery and limits](workflow-continuation-2026-11-02.md). Full platform acceptance remains partial.

The [GUI usability refresh](../tutorials/gui-quickstart.md) adds Home, modern shared styling, purpose-based/searchable navigation, responsive sidebar, contextual help, clearer launch/Stop feedback and a selector for every control page. This is UI work; full robot/extension acceptance remains partial.

[Native interactive architecture workspace](evidence/architecture-explorer-2026-11-02/README.md) is delivered inside the existing Health tab, labeled **Learn & diagnose**: twelve diagram views, six tours, linked tutorials/source/package browsing, glossary, networking playground and opt-in actual ROS discovery/QoS. Installed UI and read-only diagnostics are checked; robot mission support remains unchanged.

Latest November 2: [automatic native fleet lift transport](evidence/automatic-floor-transport-2026-11-02/README.md) completed one Bumperbot L0-L1-L0 with autonomous boarding, map/costmap transitions and settled exits. The GUI Facility request is implemented. A real native SDK L0-L1-L0 mission also passed in 359.063 wall seconds; actual SDK process-loss/resumption held the car and required explicit re-enablement. Broader multi-robot cases remain separate. Full platform acceptance remains partial.

[Latest fleet energy/RMF continuation](fleet-continuation-2026-11-02.md): actual source-bound Bumperbot/Labbot effort/rate readback, Bumperbot authored charge/departure/feedback-loss case, exclusive floor/AMCL frame ownership and an actual native RMF physical-door/settled-dock route. The later real SDK multi-floor round-trip is measured; broader qualification remains.

[Earlier native-form delivery](native-forms-2026-10-30.md): measured snake 2D/3D acquisition and saved-map navigation, surface-vessel mapping/two-goal route, AUV acquisition and real articulated flipper/Drive controls. That checkpoint had 151 profiles / 81 selectable families, with 52 worlds / 40 families. Older dated entries below retain their historical scope.

[October 30 amphibious/facility delivery](amphibious-facility-2026-10-30.md): actual sprung shore round-trip/RGB-D acquisition and physical door/lift/dock controls. Current installed GUI: 152 profiles / 82 robot families and 54 worlds / 42 families. That checkpoint left energy unknown; the later named November 2 source-readback/model cases supersede that energy scope.

[November 2 fleet continuation](evidence/fleet-floor-map-transition-2026-11-02/README.md): one Bumperbot physically rode L0-L1-L0 in `fleet_facility`; fresh body observations drove per-member floor classification and the `map.yaml` → `map_L1.yaml` → `map.yaml` Nav2 transitions. That earlier floor case left energy unknown; broader RMF/fleet acceptance is still open.

**Current checkpoint: November 3, 2026; master, curves/terrain/concurrency continuation from `43473387`.
Platform and full extension partial.**

**Isaac ownership correction:** the existing `source_gait_controller` exclusively
publishes `/gait/state` and owns operator leases, Arm, terrain enable and Stop.
The spawner publishes actual diagnostics on `/gait/plant_state`; runtime debug
flags do not establish walking or mission success. The final native trial 13
passed the full 10 simulation-second travel + 2 second hold screen: 0.1926 m
actual body progress and 0.0008 m held drift in 276.177 wall seconds, within
the explicit 600 second budget. Trial 12's 180 second timeout remains a failure.
The same octopod low-relief screen now has actual receipts on all four backends.
Earlier schema-only/runtime-flag claims were not physical mission qualification.

**Fleet follow-up:** the latest four-stop trial completed alpha's physical L1
parking and gamma's independent route, then correctly rejected beta's false
Nav2 arrival while its body remained at the lift sill. Subsequent mesh/native
bevel trials failed too and were withdrawn. The original flat deck is restored;
the authored force PID now settles the leveling residual with a 0.1 mm initial
door-admission threshold and the original 3 mm continuous load/floor tracking
bound, retaining mass, force and speed limits. The full
wave is being repeated; source/build checks do not qualify it. Failed results and the actual first parked endpoint
are preserved in the November 3 receipt.
The level-car repeat exposed a car panel rubbing the neighboring fixed floor;
10 mm lower panel clearance retains its upper edge and actuator limits.
Trial 10 completed three parked endpoints but interrupted Labbot's return
boarding when the initial precision threshold was also applied during loading.
The final two-stage gate preserves the original continuous tracking bound;
all four parked endpoints are required from its new repeat before accepting
the full wave.
That repeat reached three completed transports, then its old 600 s queue wait
canceled the final return. The facility now declares 1800 s queue waiting
with an immutable per-stop expiry, preserving the 600 s default elsewhere
and all live feedback/ownership guards. Trial 12 was stopped at the user's
request after 319.046 wall seconds, with one parked L1 endpoint recorded;
the full repeat remains pending after resumption.

**Occupied recovery protocol:** `fleet_controller.py` now tracks
`occupied`/`occupied_at`/`recovery_initiator`/`recovery_target` per member
and wires `_initiate_recovery` into `_traffic_recovery_tick` so a member
blocked by an occupied peer in the lift car initiates the peer's recovery
instead of yielding. `_occupy_member`, `_unoccupy_member` and
`_complete_recovery` are implemented. All fleet unit tests pass (129). The
physical two-member L0→L1→L0 parking wave and occupied recovery campaign
remain pending a fresh Gazebo run.

[Current workflow delivery and limits](workflows-2026-10-27.md),
[actual receipts](evidence/workflows-2026-10-27/README.md),
[remaining-work guide](../REMAINING_WORK_GUIDE.md).

| Area | Delivered / measured | Remaining |
|---|---|---|
| Catalog | Seven registrations restored; grouped complete robot/world families and the new `gait_low_relief` example | Changed-source qualification and additional reviewed imports; catalog counts are not mission acceptance |
| Fleet | Native sessions/queues/traffic/RMF/coverage; physical facility door/lift/dock, source-bound actuator energy/authored charging and native RMF door/dock route; one measured Bumperbot L0-L1-L0 ride with observed per-member floor/map switching; actual conflict and settled batch cases | Broader SDK conflict/loss, calibrated energy/RMF scheduling, broader conflict/loss, other robot/floor/map/backend transport, contact and larger-fleet missions |
| Aerial swarm | Native multi-FCU controls/workloads; actual nav_empty two-drone range-reference formation and operator-loss landing | Larger groups, other maps/behaviors and member-loss/contact cases |
| Marine | Actual sensor-based map acquisition/export/protected reload/localization and completed ROV route; AUV automatic acquisition, a source-checked 20° tank curve/settled arrival and surface-vessel mapping/two-goal arrival | Further AUV/localization/obstacle/current/loss missions |
| Multi-leg | Source FK/contact odometry, map export/reload/Nav2; hexapod navigation and octopod 3D database; four backend adapters and actual octopod low-relief travel/hold on all four engines | Per-model terrain/recovery/higher-mode/backend qualification |
| Additional forms | Complete snake, surface, sprung amphibious and fixed/actuated tracked sources; actual shore round-trip/mapping, snake saved-map Nav2 and flipper/Drive cases | Further terrain/slip/recovery, articulated-track navigation, other maps/backends |
| Experiments | Actual Nav2/fleet/marine/gait/aerial producers, artifacts/endpoints, fleet batch reset and cleanup | More cases, applied seeds and contacts/clearance |
| Original roadmap | Existing wheeled/Panda/flight/MOLAR/training certificates retained | Detailed remaining car, perception, manipulation, policy transfer/comparison/release work |

Earlier October 26 completion claims from tests/metadata/world loading remain
superseded. Historical failed artifacts and successful exact-cell results are
preserved; the new receipt never relabels them.

Simulator estimation, SLAM, volumetric routes, fleet traffic and Isaac contact
are software/simulator work. They do not wait for physical robot hardware or
terrain-provider setup for the five already installed water worlds. Real sensor
calibration, physical joystick and optional Bumperbot HIL remain separate.

Go2's first trained policy, `go2_walk_r1` (2,000 iterations, 24.58 M
steps, 73 min on the CPU), was measured through the normal launch on
`nav_empty` ([evidence](evidence/training-2026-10-19/README.md)). It walks,
arcs, reverses, strafes, stops and turns on the spot in MuJoCo, Gazebo and
Isaac (spin 0.98 / 0.83 / 0.64 of 1.0 rad/s; the rl_sar policy manages
0.01 / 0.02 / 0.43). Isaac forward speed is only 0.22 of 0.4 m/s. These
are one-run drive screens, not navigation or terrain qualification. Round
57 measured the October 19 fixes: the MuJoCo small_house slam drive went
from 1.49 m to 1.3 cm RMSE, and the rear-steer car now passes the slalom
in four backends and the full course in MuJoCo. Matrix: 626 reports, 294
cells, 282 passed and 11 failed. Earlier marine map-save failures and
RMF stalls are retained; corrected code needs its own successful mission receipt.

The earlier documentation-only checkpoint performed no new runtime qualification; the latest native receipt records its own continuation measurements. The dated
entries below preserve earlier source and measurement scopes; their old
"ongoing/queued" summaries do not override the current guide and ledger.

October 19 (later): **a Training page trains legged policies**
([guide](../tutorials/legged-policy-training.md)).
- EXPERIMENTS → Policy training, or `ros2 run robot_lab_adapter
  legged-train`. PPO trains Go2, A1 or B2 to walk, turn in place, stand
  or recover from pushes, in batched MuJoCo built from the bridge's own
  model and PD actuators, in the contract of each robot's rl_sar policy.
- The page follows a run live, stops it with a checkpoint and export,
  evaluates the exported ONNX through the deployment code and hands it to
  Launch as `legged_policy:=<directory>`, for its own robot only.
- Implemented and experimental. A smoke run trains, exports and evaluates
  end to end. The first real run is in progress (above); no trained policy
  is qualified yet.

Rounds 51-56 ([evidence](evidence/rounds-2026-10-19/README.md)):
- Go2 passes nav_obstacle seeds 1-3 in Isaac with forward arcs (no turn in
  place, which the policy does not hold there). It now passes in all three
  of MuJoCo, Gazebo and Isaac.
- Car publisher loss passes in all six cells. The car course passes in 2
  of 12 cells: the slalom mostly passes, but parking misses the 10°
  heading because the car goal checker ignores heading.
- Camera calibration passes in MuJoCo and PyBullet. Isaac fails on RMS
  (its camera noise) and Gazebo on a 5 px principal point.
- Clean host at `e3821b8`: every step passes, Isaac included (its build's
  external links are now mounted).
- Matrix: 619 reports, 291 cells, 278 passed and 12 failed screens
  ([what changed](evidence/support-matrix-2026-10-19/README.md)).

October 19: **the MOLAR family runs in all four simulators on the detailed
CELISCA floors** ([evidence](evidence/molar-hri-2026-10-16/README.md),
[guide](../tutorials/molar-hri-simulation.md)).
- The normal-GUI check covers drive, W+A turn, lift to 0.68 m, both
  coupled telescope stages to 0.14 m (0.28 m tip), roller, Stop and
  heartbeat loss. It passes for `molar_hri` in Gazebo, MuJoCo, PyBullet and
  Isaac on `nav_empty` and both detailed floors, and for `probot_l` on
  `nav_empty`. An earlier agent's MuJoCo run never moved; Gazebo and Isaac
  had no runs.
- Nine backend fixes got there. Among them: implicit integration and a
  gravity feedforward for the slides; activity and base motion from
  position change (Isaac's velocities jitter); Gazebo caster friction and
  hard stops below the controlled range (DART); and Isaac leaving the
  floors' coincident sliver triangles to its ground plane.
- The other agent's hardening of October 19 is committed (`b5ae10d`): a
  shared effort budget, excursion-aware activity, Gazebo feedback
  validation and STL floor collision.

October 16: **the open items were worked through**, with each cause found
before the fix ([evidence](evidence/open-items-2026-10-16/README.md)).
- MPPI with an RPP arrival assist reaches 15/15 goals (7/15 before).
- The MuJoCo/PyBullet floor lift was the renderers' optical centre
  (MuJoCo's multisampled depth, TinyRenderer's axis); it now reads 0 mm.
- MuJoCo's small_house was 100x too large through a stale mesh cache; it
  now matches its map and draws Gazebo's textures, as PyBullet and Isaac
  do.
- B2 walks in Isaac with a DC-motor actuator on the training floor (0.68
  m/s overshoot before) and passes its three Isaac obstacle missions.
- G1 passes 3/3 in Isaac at a 0.12 m goal (0.256 m before).
- Go2 with a wider planner inflation passes 3/3 in MuJoCo and Gazebo. In
  Isaac, seed 1 ends 0.283 m out (over the 0.25 m screen) and seed 3 still
  aborts. Rotating in place first failed all three Isaac seeds and was
  reverted: the Go2 stops turning on the spot after 1-2 s there.
- Bumperbot's Gazebo slam drive went from 10.2-10.5 cm to 6.4 cm RMSE
  with a one-sample twist window; the cars reach 1-2.5 cm.
- Isaac's camera stays noisy. No anti-aliasing mode or RaytracedLighting
  changed it, PathTracing crashed Kit, and MinimalRendering is noise-free
  but loses the untextured scene.
- The cars retry their approach. The car course, calibration room,
  publisher loss and clean-host Gazebo/Isaac steps are implemented and
  queued for measurement.

October 15 AUV continuation: **native Tethys propeller/fins, explicit trim
and experimental Marine cruise guidance** are installed. One actual GUI reef
run reaches 1.68886 m for a 1.70 m target and 1.70029 m during the following
turn. Both vehicles now use the installed Fortress added-mass sign convention;
the corrected ROV has its own tank surge/depth/Stop diagnostic. AUV Stop
zeros propulsion/fins and allows physical coasting. Independent underwater

October 29: **Aerial R10.3 continuation is measured** on `nav_empty`: two X500s'
takeoff corridor checks pass (check_position air1 [-0.5,-0.5,0.22726] m,
air2 [-3.5,-0.5,0.22649] m); native PX4 EKF range reference applied
(`EKF2_HGT_REF=2`); the adapter's formation-altitude trim is implemented and
unit-tested; bounded flight trials recorded. Establishment of
formation-error/altitude and landing/disarm metrics blocked on a
driver-protocol fix. [Receipt](evidence/aerial-r103-2026-10-29/README.md).
estimation, saved SLAM/navigation, other backends and broader qualification
remain open. [Guide](../tutorials/tethys-auv.md),
[source/measurement scope](auv-2026-10-15.md).

October 15 multi-leg continuation: complete **source hexapod, Laboratory
octopod and articulated centipede** now have native MuJoCo Gait/Drive,
source-stance previews and automatic compatible mode/command selection.
Short actual GUI inputs measure about 0.0974/0.1760/0.1252 m forward motion
and held Stop. A second centipede run after timestamp/reset guards measures
0.1235 m. Eight source/contact/IK checks and 19 typed composition checks pass.
Terrain/recovery, independent estimation, SLAM/navigation, other backends and
broader missions remain pending. [Guide](../tutorials/multi-leg-gaits.md),
[exact source/diagnostic scope](gaits-2026-10-15.md).

October 15 marine continuation: **Laboratory ROV**, five actual water/collision
worlds and the native Launch **Marine** controls are implemented experimentally
on Gazebo Fortress. The normal GUI tank run measures physical surge, 1.00 →
1.19 → 1.01 m depth changes and zero-thrust Stop. The observer remains
simulator-pose based; independent underwater estimation, complete AUV, saved
SLAM, volumetric navigation and other backend force adapters remain open.
Seven focused source/allocation checks and seven affected packages build.
[Operator/agent guide](../tutorials/marine-rov.md),
[actual receipt, failures and gaps](marine-2026-10-15.md).

October 15: **R10 is first**. The native Fleet & Swarm tab starts a single
Gazebo world with named Bumperbot/Labbot instances, separate TF/sensors and
source wheel controllers, latched group/instance Drive, actual Nav2 dispatch/
allocation and four ground group kernels. One GUI nav_empty diagnostic records
0.76880/0.71445 m independent movement, a Nav2 result at 0.06218 m physical error,
formation motion, heartbeat-loss Stop and isolated reset without clock rewind.
Settled arrival, contacts and broader mission/backend acceptance remain open;
13 focused checks pass. Marine/gait and the remaining fleet/swarm integrations
precede the older roadmap. [Guide](../tutorials/fleet-and-swarm.md),
[scope, failures and gaps](fleet-2026-10-15.md).

The October 14 next extension is now scoped as R10: shared-world fleets,
fleet management, ground/aerial swarms, underwater robots/maps and six/eight/
many-legged robot families. Source research and agent instructions are
recorded. The latest instruction puts R10 first: shared-world Gazebo base/GUI
first ROV and first multi-leg gait implementations are now partial, followed by remaining marine/fleet integrations and legged missions,
then the previous roadmap. GUI Health shows the same status.
[Detailed guide](../NEXT_EXTENSION_GUIDE.md).

October 14 hand integration: four source hand profiles now have experimental
coordinated poses, source PID/tendon actuation, individual finger groups,
measured external contacts/effort and guarded advancement. Normal GUI
DEX-EE/Robotiq movement diagnostics, actual GUI free-cube contact/release
and 34 focused checks are recorded. Fixture/adapter forwarding, actual support/
contact-loss state and collision-based placement are repaired;
stable grasp/release, all templates/objects and other backends remain pending.
[Guide](../tutorials/native-hand-controls.md),
[scope and retained failure](native-hands-2026-10-14.md).

October 14 aerial integration: an opt-in mapped/depth route layer now combines
actual RTAB-Map clouds and registered depth with static-world planning, rechecks
before execution and requests Hold on blocked/stale observations. GUI selects
sensing/mapping dependencies and shows ages. Four packages build and 23 SDK
checks pass; ROS fixture inputs are explicitly synthetic, with no new flight
qualification. [Guide](../tutorials/mapped-drone-planning.md),
[scope/remaining work](aerial-obstacles-2026-10-14.md).

October 14: thirteen native fixed arms now have experimental MoveIt KDL/OMPL
planning, original-actuator trajectory execution and normal GUI command
autofill. Actual GUI UR5e and SO101 reaches on MuJoCo/nav_empty have 0.489 mm
and 0.147 mm endpoint errors. The other eleven arms, objects, interruptions,
additional worlds and backends remain unqualified.
[Guide](../tutorials/native-arm-planning.md),
[implementation and retained failures](native-arm-planning-2026-10-14.md).



- **October 14: R5.8.native_hands (Codex).** Module, controller guard and resized geometry are validated in CI; the adapter-level displayed grasp→held→released integration test now passes end to end and the whole-plant GUI launch mission is retained as pending. Every native adapter (robotiq_2f85, robotiq_2f85_v4, umi_gripper, shadow_dexee) now derives a documented free object from its measured distal pads (`object_geometry`): closing-axis half-size `min(.32*span, .032)`, transverse `min(.03, .32*span)`, seated between the pads at the open pose. `NativeHandControl` reports measured two-sided force via `object_contacts()` and `check_guard` gates on it; `grasp_object`/`release_object` drive the documented free object without asserting stability; the MuJoCo display `grasp_fixture` generalized through an `adapter` parameter (`adapter=''` preserves the legacy Panda bundle). `test_native_asset_display_grasp_fixture.py` (robotiq_2f85_v4 adapter) exercises the same display+controller+simulation loop the launch uses: the display authors the free cube between the measured distal pads at pad height, `hand_grasp` reaches `holding` on measured two-sided contact, and `hand_release` frees it under contact physics. Verified by 78 fast/physics/display integration tests and a clean 26-package `colcon build` (exit 0). A real installed-adapter full GUI-launch grasp/held/release mission remains pending full-launch validation.

October 13: implemented on master, experimental.

- **Car controls (R7.8.bicycle, Codex).** Three additional source-profile
  controllers—bicycle pure pursuit, Stanley and steering-rate MPC—serve a
  separate Nav2 FollowPath action with actual odometry, full-footprint stopping
  checks and car-safe cancellation/heading handling. GUI Motion controller
  selects them on Ackermann/rear-steer cars, with forward DUBIN planning.
  Numerical/installation checks are separate from pending physical missions.
  [Guide](../tutorials/bicycle-control.md), [scope](continuation-2026-10-13-codex.md).

- **Control (R7.8).** Six path-tracking controllers now drive through
  Nav2's FollowPath: PID with anti-windup, LQR, constrained linear MPC,
  nonlinear MPC, feedback linearisation and backstepping. They are
  selected with `control:=` or the GUI's Motion controller slot.
  - The same control ids used to start side-topic demonstration nodes.
  - A shared supervisor rotates the robot in place, stops it before
    collisions and stops it when the pose goes stale (watchdog).
  - A model-plant benchmark covers tracking, disturbance, stability
    envelope, saturation and compute time. Nonlinear MPC tracks 90°
    corners eight times closer than the others. LQR has a false
    equilibrium 1 m off the path at 90° or more.
  - [Evidence](evidence/r78-control-benchmark-2026-10-13/README.md),
    [tutorial](../tutorials/control_comparison.md).
- **Control in Gazebo.** All six controllers reached all 15 nav_maze goals
  for Bumperbot. Backstepping and LQR held the plan closest, at 5.3 and
  5.6 cm cross-track RMS.
- **Sensor fusion (R7.5).** The fusion ids now run real filters:
  complementary, Mahony, Madgwick and a new attitude ESKF, plus a
  wheel+gyro EKF, an EKF with GNSS and a UKF. Before, the complementary
  filter's axes were swapped and the "UKF" was dead reckoning.
  - On modelled sensors, the ESKF holds tilt to 0.46° RMS. The gyro-heading
    EKF keeps position to 0.42 m over 300 s, where wheel dead reckoning
    drifts 18 m.
  - On recorded Gazebo IMU data (2026-10-15), the wheel+gyro EKF holds
    Bumperbot to 1.3 cm over 25 m (wheels alone 9.8 cm). On a walking Go2
    trunk the complementary filter tracks tilt best (0.25° RMS) and the
    ESKF worst (0.78°), the reverse of the modelled ranking.
  - [Evidence](evidence/r75-fusion-benchmark-2026-10-13/README.md),
    [tutorial](../tutorials/sensor_fusion_comparison.md).
- **Perception, localization, state estimation (R7.2-R7.4).** The ids now
  run real methods, each measured offline with known truth; localization,
  state estimation and perception are also measured on recorded simulator
  scans and AMCL fixes, and perception on live depth cameras.
  - The three cataloged perception ids now run (2026-10-15, implemented,
    experimental). `depth_image_to_pointcloud` turns depth images into
    clouds in all four simulators, 3.3-6.6 ms each, and the ground and
    cluster scores on its clouds match Gazebo's own. These are the first
    depth-cloud scores for MuJoCo, PyBullet and Isaac
    ([evidence](evidence/r72-perception-benchmark-2026-10-13/depth-node/README.md)).
  - The simulators' camera info put the principal point half a pixel off,
    at (160, 120) for a 320 x 240 image. Depth geometry and a chessboard
    calibration in Gazebo both place it at the pixel centres,
    (159.5, 119.5). The lab's MuJoCo, PyBullet and Isaac cameras now
    publish that.
  - `feature_detection` is feature-based RGB-D visual odometry. In Gazebo's
    textured small_house it drifts 2.9% with ORB at 30 Hz. It fails in
    flat-shaded worlds, on MuJoCo's untextured renders and on Isaac's
    noisy RGB
    ([evidence](evidence/r72-perception-benchmark-2026-10-13/feature-odometry/README.md)).
    Since 2026-10-16 MuJoCo, PyBullet and Isaac draw the worlds' textured
    Collada visuals. MuJoCo's small_house scores like Gazebo's (edge
    correlation 0.47 against 0.46, grey contrast 60 against 54, 18
    before). The rerun drives and the Isaac noise fix are being measured
    ([evidence](evidence/open-items-2026-10-16/README.md)).
  - The remaining MuJoCo/PyBullet floor lift (1.5-2 mm per metre) was
    the renderers' own optical centre. MuJoCo read depth from one sample
    of a 4x multisampled buffer, 3/8 px off; PyBullet's TinyRenderer has
    its axis at (w/2, h/2 - 1). Depth now renders single-sample and
    PyBullet's camera info says (160, 119); a controlled floor reads 0 mm.
  - `camera_calibration` calibrates from chessboard views; a Gazebo board
    run gives the principal point within 0.13 px and fx 0.7% short
    ([evidence](evidence/r72-perception-benchmark-2026-10-13/calibration/README.md)).
    A calibration room with 14 fixed boards
    (`scripts/r7_2_calibration_room_check.sh`) extends this to MuJoCo,
    PyBullet and Isaac; its runs are pending.
  - Perception: KD-tree clustering, adaptive scan breakpoints and a refined
    RANSAC. RANSAC finds all of a 2° floor where a height threshold finds
    43%. On a live Gazebo RGB-D stream the cloud nodes turned out to
    segment in the camera's optical frame, where neither method found the
    floor; in the robot frame both now find all of it (precision 0.97-0.99)
    ([evidence](evidence/r72-perception-benchmark-2026-10-13/README.md),
    [tutorial](../tutorials/perception_comparison.md)). On recorded Gazebo
    and MuJoCo `/scan` the same kernels split maze wall corners: single
    linkage and the fixed scan clusterer lead (F1 0.66-0.67; precision 0.85,
    recall 0.54) where adaptive breakpoints and DBSCAN fragment the walls
    ([live evidence](evidence/r72-perception-benchmark-2026-10-13/live/README.md)).
  - Localization: point-to-point and point-to-line ICP, NDT and correlative
    matching against the map. On ray-cast nav_maze scans they hold 7-24 mm
    where biased odometry drifts 0.55 m; on recorded Gazebo and MuJoCo
    scans 3.6-5.3 cm, against 7.9-8.8 cm for the AMCL that ran with them
    ([evidence](evidence/r73-localization-benchmark-2026-10-13/README.md),
    [tutorial](../tutorials/localization_comparison.md)).
  - State estimation: CV Kalman, CTRV EKF/UKF, particle filter, IMM and a
    window smoother on noisy position fixes: 0.16-0.19 m from 0.43 m raw
    fixes ([evidence](evidence/r74-state-estimation-benchmark-2026-10-13/README.md),
    [tutorial](../tutorials/state_estimation_comparison.md)). On the real
    ~1.6 Hz AMCL fixes the R7.3 runs recorded they do not beat the raw
    fixes (0.08-0.12 m vs 0.08-0.09 m); a good, correlated localizer leaves
    a white-noise filter nothing to remove
    ([live evidence](evidence/r74-state-estimation-benchmark-2026-10-13/live/README.md)).
- **Walking robots navigate (P7).** Leg kinematic odometry feeds the EKF,
  and slam/nav modes select each robot's policy. Over three goal seeds
  (2026-10-15):
  - A1 passes 3/3 in MuJoCo and Isaac; G1 3/3 in both, Isaac after its
    inflation was widened (2026-10-16; 2/3 before). With a 0.12 m goal
    the G1 ends 0.015-0.171 m from truth in both (0.256 m before), inside
    the matrix's 0.25 m screen.
  - Go2 passes 3/3 in MuJoCo and **3/3 in Gazebo**, and 2/3 in Isaac:
    seed 3 stopped on "collision ahead" beside the block. Go2's planner
    inflation is now 0.7 m (`26b961e`); its rerun in all three is pending.
  - B2 passes 2/3 in MuJoCo; the miss is 4 mm over the 0.30 m test. In
    Isaac B2 now walks (below); its first Isaac missions are running.

  Robots that cannot turn on the spot there (Go2 in MuJoCo/Gazebo) or are
  too long to (B2) use the new forward_arc navigation: forward-only
  Hybrid-A* curves with their footprint, and no spin or back-up recovery.
  It cured their aborts beside the block at the nav_obstacle start. B2 and
  G1 first stood still at the 0.2 m/s approach speed; their minimum speeds
  are now 0.4 and 0.3 m/s.
  - The G1's Isaac "start in lethal space" is explained. The G1 walked
    0.44 m from the west wall while still turning, and its leg-odometry
    estimate sat 0.1-0.2 m nearer. That put its centre at the 0.3 m
    inscribed radius, which the grid planner counts as a collision.
  - Walking robots also map: in slam mode on leg odometry, slam_toolbox
    held every walking robot within 4.5-7.1 cm RMSE of truth over a 26 m
    loop (MuJoCo, Isaac, Gazebo), and the MuJoCo/Isaac maps place every
    wall cell on a real wall. The mecanum and 4WS cars map the same loop on
    their wheel odometry to 1.1-2.5 cm in every backend
    ([evidence](evidence/p7-legged-slam-mapping-2026-10-13/README.md)).
    Driven sideways at a fixed heading (2026-10-15), the 4WS crab and
    in_phase patterns hold 0.9-1.7 cm in MuJoCo and Gazebo. The strafing
    mecanum car holds 2.4 cm in MuJoCo and 11 cm in Gazebo, where roller
    slip leaves its odometry 1.02 m off.
  - Bumperbot is the exception in Gazebo: slam_toolbox ends 9.6 cm from
    truth, while the EKF odometry it is given holds 2.7 cm. Its heading
    slips about 0.9° at the first 90° turn.
    - The EKF is not the cause: wheel odometry gives 10.2 cm, the EKF
      10.5 cm (2026-10-16).
    - Bumperbot's odometry TF trails truth by 20 ms (the cars: 0-5 ms).
      Its diff-drive controller averaged the twist over 0.1 s; it now
      reports the latest sample (`5a995e3`).
    - The rerun is pending.
  - Gazebo Go2 now starts standing, and with its physics step capped at
    2 ms (the worlds' 10 ms had run its 500 Hz PD loop at 100 Hz) it walks
    the whole mapping loop and passes the mission
    ([evidence](evidence/p7-legged-navigation-2026-10-13/README.md),
    [tutorial](../tutorials/legged-policies.md)).
- **Planner reruns.** With a clearance margin, RRT/RRT\* reach 14/15 goals
  (were 8 and 9) and Voronoi 15/15. MPPI capped at 0.3 m/s still reaches
  7/15: it gets within 0.05-0.19 m but does not settle into Bumperbot's
  tight arrival window. Stronger goal critics made it worse (6/15) and were
  reverted. With an RPP `Arrival` controller that finishes a failed MPPI
  approach on the same path (`99e2e78`), MPPI reaches **15/15**,
  0.028-0.148 m from truth (2026-10-16; MPPI plus the assist).
- **Missions.**
  - Workflow/reset screens pass 8/8 for Labbot and Bumperbot in all four
    backends ([evidence](evidence/r61-workflow-reset-2026-10-13/README.md)).
  - 4WS/mecanum obstacle missions: 13 of 20 passed first, 19 of 20 on
    the rerun with a wider arrival window, and the mecanum rerun with the
    same window passes in all four backends. Every 4WS pattern and the
    mecanum car passed seed 1 in every backend
    ([evidence](evidence/r56-4ws-missions-2026-10-13/README.md)).
  - Over goal seeds 2 and 3 (2026-10-15), 4WS ackermann, pivot and the
    mecanum car pass 24/24. The cars passed 13/24, missing the near-obstacle
    goal by 0.26-0.36 m against the 0.30 m limit
    ([evidence](evidence/wheeled-repeats-2026-10-15/README.md)).
  - Crab and in_phase first aborted that goal in all 16 runs. A recording
    of DWB's scores showed why: it sampled only forward translation, the
    goal lay behind the base, and standing still scored best. **With
    backward sampling (`ae2989c`, 2026-10-16) they pass 24/24** over seeds
    1-3 in all four backends, 0.006-0.159 m from truth.
  - Car obstacle missions (Ackermann, rear-steer, anti-Ackermann): **10 of
    12** pass. MuJoCo rear-steer hit the tf2 freeze; Gazebo Ackermann
    aborted its detour after repeated collision-ahead stops
    ([evidence](evidence/r55-car-missions-2026-10-13/README.md)).
  - **Cars, 2026-10-16: 35 of 36 pass** over seeds 1-3 in all four
    backends, both goals 0.002-0.224 m from truth
    ([evidence](evidence/car-missions-2026-10-16/README.md)). Two
    configuration fixes got there:
    - The cars had kept Nav2's 0.25 m goal tolerance and stopped at its
      edge; they now use 0.1 m (`ac71687`, 32 of 36).
    - Their planner inflation was below their swept radius, so in four
      runs the body touched the block beside the route and the replan
      aborted. A 0.6 m inflation fixed those (`32c9cf1`).
    - One MuJoCo anti-Ackermann goal stalled 0.15 m out, unable to settle
      inside 0.1 m without turning on the spot. The car tree now backs up
      and retries three times (`51c7543`): that cell and the two other
      weakest pass (0.062-0.139 m, 2026-10-16).
  - A car course (cone slalom and nose-in parking bay, with footprint
    clearance, curvature and final heading checks; `scripts/sim_car_course.sh`)
    is implemented; its runs are pending.
- **Two simulations at once (R8.3, 2026-10-15).** The concurrent
  coordinator's Nav2 workload had never run; three bugs stopped it and are
  fixed.
  - MuJoCo and PyBullet Bumperbot jobs then reach both Nav2 goals within
    2-10 cm of truth, one at a time and side by side, with unchanged
    real-time factors.
  - A memory budget stops only its own job, a coordinator cancel aborts
    the running goal within 3 s, and no process is left behind
    ([evidence](evidence/r83-concurrency-2026-10-15/README.md)).
- **Gazebo cars.** The car description had no ground-truth publisher, so
  Gazebo car missions timed out; it now has one, in the spawned
  description too.
- **Isaac mecanum strafe fixed.** PhysX rolled each roller's 12-sided
  convex collision facet by facet, so the rollers turned at half speed.
  With capsule collisions the car strafes at 0.290-0.293 of 0.3 m/s with
  no drift, and the obstacle mission passes
  ([evidence](evidence/p56-drive-patterns-2026-10-12/README.md)).
- **Stale transforms.** In 9 of about 90 recent Nav2 trials (R4.3, the
  planner comparisons and the car missions), a Nav2 server's whole TF view
  froze while AMCL kept publishing. The robot then spun in place, overshot
  its goal, or the planner started from an old pose.
  - The probe has since caught it twice. A fresh listener kept receiving
    `map -> odom` while controller_server's newest transform stayed fixed.
  - So the server's subscription stops, not the publisher.
  - **Cause:** an ABBA deadlock in the installed tf2/tf2_ros 0.25.23
    ([ros2/geometry2#992](https://github.com/ros2/geometry2/issues/992)),
    fixed upstream in 0.25.24.
  - 0.25.24 ran first as a workspace overlay
    (`scripts/build_tf2_deadlock_fix.sh`, 06:52). Apt then upgraded the
    system packages to 0.25.24 (10:32), and the overlay was removed.
  - With 0.25.24, the R4.3 protocol passes 30/30 goals, and 46 Nav2
    launches show no freeze, where about 4-5 were expected
    ([evidence](evidence/r43-planner-comparison-2026-10-12/tf2-0.25.24-2026-10-13/README.md)).

October 12 (later): measured on master.

- **Celisca navigation.** The Celisca mission passes in all 32 cells (4
  simulators x Labbot/Bumperbot x plain/furnished floors 1-2). Each
  mission is a detour goal, cancel/stop, resume and near-obstacle goal.
  Final error vs truth is at most 0.139 m.
  - The furnished maps now contain their furniture.
  - Labbot and Bumperbot now default to Regulated Pure Pursuit with 0.55 m
    inflation, because DWB stops at a furnished wall end (recorded); DWB
    stays selectable.
  - [Evidence](evidence/p3-celisca-missions-2026-10-12/README.md).
- **MuJoCo speed.** Large-world MuJoCo steps are about twice as fast, with
  identical contacts. Labbot on celisca_floor_1 runs at RTF 0.675 (was
  0.31). [Evidence](evidence/p4-mujoco-step-2026-10-12/README.md).
- **Legged policies.** Model-matched rl_sar policies walk on `/cmd_vel`
  through each backend's in-step PD path.
  [Evidence](evidence/p7-rl-sar-mujoco-walk-2026-10-12/README.md),
  [tutorial](../tutorials/legged-policies.md).
  - MuJoCo: Go2, A1, B2, Go2W and the Unitree G1 29-DoF humanoid.
  - Isaac (PhysX drives at 200 Hz): Go2, A1, Go2W and G1. B2 overshot
    there (0.68 m/s for 0.4) and drifted after the stop. With Isaac Lab's
    DC-motor actuator, which its gains and limits match, and the
    friction-1 training floor, it walks 0.29 m/s and stops dead, as in
    MuJoCo (2026-10-16, now its Isaac default).
  - Gazebo (effort trajectory controller with the policy gains): Go2.
  - G1 is the first humanoid walking here from a downloaded policy: a
    recurrent LSTM actor, exported with its state as explicit inputs.
    It does 0.38-0.39 m/s straight, spins and strafes in MuJoCo and Isaac.
  - Isaac and Gazebo offer localization for these robots; mapping and
    navigation stay gated.
- **Planner comparisons.** These run on Bumperbot in nav_maze under
  Gazebo, with identical seeded goals for every planner.
  - The R4.3 predeclared A* vs NavFn comparison is done: 14/15 against
    15/15, time ratio 0.98
    ([evidence](evidence/r43-planner-comparison-2026-10-12/README.md)).
  - The five-controller local planning comparison is the first measured
    R9.2 tutorial ([tutorial](../tutorials/local_planning_comparison.md)).
  - The robot_lab RRT/RRT*/PRM/Voronoi planners and the pure-pursuit and
    follow-the-gap controllers now serve Nav2's actions. Selecting them
    therefore really plans and drives.
- **Drive patterns.** All 4WS steering patterns and mecanum drive in all
  four backends
  ([evidence](evidence/p56-drive-patterns-2026-10-12/README.md)).
- **Licenses.** 118 of 125 declared dependencies are resolved from
  installed metadata
  ([evidence](evidence/r91-license-inventory-2026-10-12/README.md)).
- **Support matrix.** It is regenerated from hashed reports: 211
  measured cells ([matrix](support-matrix.md)).
- **PX4 cleanup.** PX4 flights get a run id, a reaper and their own
  Harmonic discovery ports. A leftover flight had flooded every Gazebo run
  with ~6,500 log lines/s. Measurement scripts isolate Gazebo discovery.

October 12: the PX4 X500 gains an experimental RGB-D variant (upstream
`x500_depth`) and RTAB-Map 3D mapping with a saved, reloadable database and
exported cloud, selectable in the GUI; one mapping and one localization
flight on nav_obstacle are recorded as implementation diagnostics
([evidence](evidence/r510-aerial-mapping-2026-10-12/README.md),
[guide](../tutorials/px4_x500.md)). The October 9 continuation below was
completed (built, installed, takeoff support-band fix, control-column layout).

The [latest October 9 continuation](implementation-continuation-2026-10-09.md)
adds persistent Drone/Drive click highlights, native Stretch coordinated
navigate/articulate tasks, selected-world takeoff corridor/ceiling checks and
actual measured Nav2 queue workloads. These implementations await physical
qualification; historical robot/CI certificates retain their source scopes.

Updated October 9, 2026. New [implementation-first work](implementation-2026-10-09.md)
adds experimental Unitree policies, native joint/hand/Cartesian teach-replay
controls, measured Panda object scenes, Stretch sensor-gated mapping/Nav2,
static PX4 3D Plan/Execute, coplanar collision reduction and real concurrent
experiments. Nine changed packages built; these implementations have pending
physical/test qualification. Testing/validation is deferred until the initial
implementation batches. The previous measured extension checkpoint stays on **`master`**;
[its evidence](evidence/extensions-finish-2026-10-08/README.md) records exact runtime
source stages, publication and checks. The project is
**partial**. The [ledger](platform-status.yaml) records owners and task states;
the [roadmap](../../ROADMAP.md) defines acceptance. Historical audits and trial reports retain their original dates, revisions, failures and measurements.

## Go2 + go2/himloco measured verification — 2026-10-12

Fast-tier acceptance on the current source stage: official `scripts/test_tiers.sh fast` -> **PASS** (1017 passed, 4 deselected, ~3.5 min, archived `fast_tier_final.log`). Go2 + `go2/himloco` bounded live smoke (ROS_DOMAIN_ID 97, `nav_empty`, headless): policy `go2/himloco` RUNNING **1783 steps, zero command sent**, base height **0.286 m**, neutral orientation, SIGINT-clean exit (archived `status.json`, `smoke-ok-final.log`, `legged-smoke-20261012c.log`). Tutorial documentation: `## Run` sections present in every tutorial; `test_p6_benchmarking.py::TutorialDocumentationTests` -> **66 passed**; per-file manifest 50/51 exit 0; isolated suite 12 passed. Measured artifacts archived on the SSD at `/workspace/molar/ledger/status/evidence/` (SUMMARY.md, logs, status.json); ledger entries in `platform-status.yaml` (October 12, 2026 entries).

## Available GUI workflows

Launch now places **Drive, Arm, Hand, Drone and their limits in a right-hand
column** beside experiment setup and command/algorithm review. Robot category
and type filters distinguish two/four wheels, two/four legs, single/dual arms,
mobile manipulators, hands and drones. Smaller windows switch between Set up
and Command & algorithms while keeping controls visible. Reopen the rebuilt
GUI to load the new layout. Read the [workspace guide](../tutorials/gui-workspace.md).

Robot and map selectors use complete parent families with exact source
variants. Components stay under their parent in Registry. **Registry →
Preview 3D** opens a native embedded viewport with orbit, pan, zoom and Fit.
Source scenes, including corrected hospital variants, are inspected across recorded stages;
textures, actors and large-mesh GPU performance remain separate work. Read the
[Registry guide](../tutorials/registry-3d.md).

Compatible algorithms and the Run/Copy command fill from the same selection.
Structural tags and a selectable asset do not grant controller or mission
support. Unsupported modes keep their actual explanations.

**Drone** now has all seven Drive buttons and gentler 0.3 rad/s yaw; actual
X500 flight/release/Stop/loss/landing pass in `nav_empty`. **Arm** adds measured
tool XYZ and 1 cm target buttons with separate Plan/Execute. The normal native
Panda/MuJoCo repeat passes submillimetre TCP errors, collision/reach rejection,
interruptions/reset and physical cube lift/release. Read the updated
[Panda](../tutorials/panda_arm.md) and [Drone](../tutorials/px4_x500.md) guides.
Occupancy v4 restores omitted open mesh walls. All 17 installed extension
worlds have real refreshed grids and unchanged spawns; 34 GUI selections
autofill their new map paths. Both bases now pass the short hospital route on
all four engines with unchanged physical endpoint/floor gates. Earlier failed
endpoints and the reverted 0.03 m experiment remain. MuJoCo performance stays
open: one matched Labbot hospital window measures 0.1305× real time.

## Measured work and its limits

| Robot or feature | Recorded working scope | Remaining qualification |
|---|---|---|
| Bumperbot and Labbot | Bounded Drive/Stop/watchdog, named mapping/reset and clear/furnished navigation screens; Celisca 20% scale/spawn repairs | Remaining Celisca/backend/mode cells, longer avoidance routes and repeated goals |
| TurtleBot3 Burger/Waffle/Waffle Pi | Twelve physical Drive/source-LDS screens and 48 localization/reset, 2D SLAM/export and clear/obstacle Nav2 screens across Gazebo, MuJoCo, PyBullet and Isaac | Other maps, longer routes, RGB rendering/vendor firmware; RGB-only cameras leave 3D SLAM unavailable |
| TurtleBot4 Standard/Lite | Eight final physical Drive/lidar/RGB-D screens and forty localization/reset, 2D/3D SLAM/export and clear/obstacle Nav2 screens across the four engines | Other maps/routes, materials, docking and vendor hazard/firmware behavior |
| Husky | Four physical Drive/sensor screens and twenty localization/reset, 2D/3D mapping/export and clear/obstacle navigation screens across all four engines; normal GUI defaults/autofill and production navigation | Additional maps/routes, payload/outdoor/vendor hardware, contacts and broader estimator qualification |
| Ackermann/rear/anti-Ackermann, 4WS and mecanum | Physical steering/roller drives, named body-truth goals and selected mapping/reset/watchdog screens | Current-setting repeats across patterns/backends/maps/modes, contacts, cancellation and long missions |
| Go2 and Berkeley Humanoid Lite | Repaired MuJoCo startup and bounded upright walks on the recorded Celisca path | BHL walk-start falls (1 of 17) and reverse; Go2 and G1 get-ups off a flat floor; remaining humanoid/quadruped policies and mission cells |
| Native Menagerie Panda | MuJoCo joint/Home/Stop, Hand, physical cube lift/release and MoveIt KDL/OMPL/FCL Plan/Execute in named static worlds | Servo, attached/dynamic objects, repeated pick/place, other arms/hands/backends and mobile manipulation |
| PX4 X500 | Real Gazebo Harmonic takeoff, hover, goals, Drive, altitude controls, landing/disarming and bounded command loss in `nav_empty`/`nav_obstacle` | Other installed worlds' spawn/ceiling/flight cells, obstacle-aware aerial planning/mapping and other backends |
| Worlds and occupancy generation | Fourteen dataset worlds/three examples; all 17 actual occupancy-v4 exports with unchanged world/spawn fields and GUI paths; eight short hospital routes; editable seeds, terrain slices and derived hospital pose/frame/static-snapshot repairs | Remaining reviewed routes/registration, disconnected regions, collision/contact/actor parity, upper hospital floors and 97 example fixtures |
| Terrain | Shared heightfield conversion and recorded Gazebo/MuJoCo/PyBullet geometry/contact screens | Separately owned GUI/provider workflow, Isaac terrain contacts and traversal missions |

Exact commands, source fingerprints, numeric outcomes and retained negatives
are linked from the [October 8 continuation](continuation-2026-10-08.md),
[checklist](CHECKLIST.md) and [support matrix](support-matrix.md). The final
control-column trials additionally measure neutral Burger/PyBullet Drive and
native Panda TCP errors of 0.00649/0.00639 m and 0.780/0.765°. These do not
rerun every earlier robot mission.

## Inventory and verification

The installed Jetson snapshot contains **137 raw launch profiles**: 24 core
and 113 installed extensions. Consolidation presents **72 complete robot
families / 112 selectable variants**, with 25 inspection components/reference
profiles kept out of standalone Launch. **43 world profiles** appear under
33 map families. The merged registry contains 139 robot records, 43 environments,
48 algorithms, 23 scenarios and 21 experiments. These are inventory counts.
Installed asset availability is host-specific.

The [evidence index](runtime-evidence-index.yaml) keeps individual positive/negative
trials and the support matrix recomputes each latest exact cell.
Unlisted cells are untested; all full-release gates remain blocked. Static
previews, catalog counts and unit tests are separate from mission evidence.

| Check | Recorded result | Scope |
|---|---|---|
| October 8 local checks | 25 core packages built; 1005 fast/one skip/four deselections, 104 GUI, 27 physics and 147 dedicated-display integration tests pass | Current source stage; recorded warnings and desktop-layout failure retained |
| October 7 local GUI | 94 passed; five additional final layout checks passed | Actual Tk layout, commands, selections, controls and resizing |
| Preceding local fast/integration stage | 936 fast passed, one skip/four deselections; 146 integration passed | Named control-column source stage; later presentation changes have focused GUI checks |
| Remote CI at `091d388` | 25-package core build; 933 fast passed/four skips/four deselections; 20 physics passed; 134 integration passed/12 skips; registry validation passed | Exact published source on the CI host, optional `orbslam3` excluded; no robot mission qualification |
| Installed/published parity | Twelve GUI/runtime files match the published revision | [Actual hashes](evidence/gui-controls-column-2026-10-07/published-source.json) |

Published runtime `f74b53f` passes required/scheduled CI (25 packages;
required fast 1002/five skips, scheduled fast 1004/three skips; 27 physics;
138 integration/13 skips; registry). Preceding MuJoCo 3.15 repair `4fe611a`
retains its separate successful CI stage. The predecessor `73fcc47` also passes required CI and Scheduled Full Test Suite
after the shared-utilities import fix. [October 8 evidence](evidence/extensions-finish-2026-10-08/README.md)
retains those exact complete logs separately from the final runtime checks. Local tests, remote CI and simulator trials keep
separate source stages and skip/failure records. A clean container now
builds the workspace, passes the fast tier and passes a MuJoCo Bumperbot
mission from rosdep and pinned pip dependencies alone
([R9.1 evidence](evidence/r91-clean-host-2026-10-15/README.md)); a Gazebo
and an Isaac mission through the NVIDIA runtime are added and pending.
Two simulations have run side by side with budgets, cancel and cleanup
([R8.3 evidence](evidence/r83-concurrency-2026-10-15/README.md)). Other
hardware, physical joystick/hardware checks and broader concurrent
qualification remain open.

## Work order for continuing agents

1. Follow **motion → saved/reloaded SLAM → navigation** for each complete
   compatible variant/backend/map. Preserve the control column and measured
   Husky/TurtleBot3/TurtleBot4/Panda/PX4 scopes; claim work in the ledger.
   Read [the AI readiness guide](../AI_ROBOT_READINESS_GUIDE.md).
2. Continue R3.6 asset/controller/license/material work and R6.5/R6.6 world,
   occupancy, collision/spawn/actor qualification. Coordinate with the owners
   of the occupancy and R6.7 terrain lanes.
3. Continue R5.10 flight-world checks, R5.7/R5.8 Servo/object/hand/backend work
   and R5.9 mobile manipulation with actual outcome measurements.
4. Resume the original wheel/legged map matrix, physical joystick, MuJoCo
   performance, sustained locomotion/recovery, fair algorithm comparisons,
   concurrency and clean-host reproduction.

Use the [agent handoff](../AGENT_HANDOFF.md),
[extension guide](../ASSET_EXTENSION_GUIDE.md),
[patch guide](../PATCH_EXECUTION_GUIDE.md) and
[workflow](../WORKFLOW.md). Work directly on `master`, preserve other agents'
edits and keep large artifacts on the mounted workspace SSD.

The later P4 camera-packing change preserves identical ROS wire messages and
passes four serialization cases plus a new physical Labbot hospital route
(0.046 m / +1.97°). Actual before/after clock windows remain about 0.13× real
time; large-map physics optimization remains open. See [the measured timing stages](evidence/extensions-finish-2026-10-08/mujoco-hospital-performance/README.md).
