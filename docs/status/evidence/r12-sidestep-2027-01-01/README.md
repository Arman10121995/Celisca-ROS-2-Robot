# A sidestep to the goal for the dogs (January 1, 2027)

**Status: adopted for the Go2 and the A1 on January 2.** With it the Go2 passes 25 of 25 hill missions (22 before) and the
A1 11 of 12 (9 before), without a fall. The B2 and every other robot keep it off. The [rules](#rules-fixed-before-the-round)
were fixed before any mission ran with it.

## Cause

With the [closest-approach goal checker](../r12-goal-arrival-2027-01-01/README.md) the dogs still end some hill
missions 0.25–0.34 m from the second goal, which lies beside an obstacle. The position estimate is not the reason.
Three distances add up:

1. The planner ends the path up to 0.10 m from a goal with little room (`GridBased.goal_shift`).
2. The dogs follow curved paths and do not turn on the spot on hills. They pass the end of the path 0.11–0.16 m to
   one side, and a robot that only walks forward and turns cannot correct that any more.
3. They walk on for 3–7 cm after the last command.

## Change

These policies also accept a sideways velocity, which the path follower never used.
`robot_lab_controller::GoalLatchingRPP` has two new parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `FollowPath.sidestep_speed` | 0.0 (off) | Speed in m/s of the straight walk to the end of the path |
| `FollowPath.sidestep_distance` | 0.35 m | Distance from the end of the path at which it starts |

Within that distance the robot keeps its heading and walks straight to the end of the path, forwards, backwards or
sideways. It does so only when its footprint is free in the local costmap all along that line; otherwise it follows
the path as before. It applies only to robots that do not turn to the goal heading (`use_rotate_to_heading: false`).
The goal checker still decides when to stop. Nothing between the follower and the policy removes the sideways part:
the command multiplexer and the relay pass whole twists, and these missions run no velocity smoother.

Item 1 stays: the sidestep aims at the end of the path, not at the goal. The expected gain is item 2.

## Can the dogs sidestep?

[sidestep_probe.py](sidestep_probe.py) stands the robot on flat ground and commands 0.2, 0.3 and 0.4 m/s for 3 s in
each of four directions ([run_probe.sh](run_probe.sh)). The policies limit the sideways command to 0.4 m/s.

| Robot | Simulator | Command | Share of the commanded distance | Largest drift across | Largest turn | Movement after the stop |
|---|---|---|---|---|---|---|
| Go2 | MuJoCo | 0.2 m/s | 82–86 % | 0.05 m | 4° | 0.02 m |
| Go2 | MuJoCo | 0.3 m/s | 87–95 % | 0.08 m | 2° | 0.05 m |
| Go2 | MuJoCo | 0.4 m/s | 88–94 % | 0.09 m | 2° | 0.05 m |
| Go2 | Gazebo | 0.2 m/s | 81–91 % | 0.05 m | 4° | 0.02 m |
| Go2 | Gazebo | 0.3 m/s | 90–96 % | 0.07 m | 3° | 0.02 m |
| Go2 | Gazebo | 0.4 m/s | 90–94 % | 0.06 m | 2° | 0.02 m |
| Go2 | Isaac | 0.2 m/s | 83–93 % | 0.06 m | 4° | 0.02 m |
| Go2 | Isaac | 0.3 m/s | 88–98 % | 0.06 m | 3° | 0.05 m |
| Go2 | Isaac | 0.4 m/s | 89–96 % | 0.07 m | 2° | 0.07 m |
| A1 | MuJoCo | 0.2 m/s | 6–76 % | 0.07 m | 9° | 0.17 m |
| A1 | MuJoCo | 0.3 m/s | 51–80 % | 0.11 m | 9° | 0.10 m |
| A1 | MuJoCo | 0.4 m/s | 66–83 % | 0.07 m | 5° | 0.15 m |
| A1 | Isaac | 0.2 m/s | 6–78 % | 0.05 m | 9° | 0.12 m |
| A1 | Isaac | 0.3 m/s | 55–83 % | 0.08 m | 10° | 0.10 m |
| A1 | Isaac | 0.4 m/s | 69–90 % | 0.08 m | 5° | 0.10 m |
| B2 | MuJoCo | 0.2 m/s | 2–6 % | 0.00 m | 11° | 0.04 m |
| B2 | MuJoCo | 0.3 m/s | 4–51 % | 0.05 m | 6° | 0.04 m |
| B2 | MuJoCo | 0.4 m/s | 5–87 % | 0.17 m | 16° | 0.03 m |
| B2 | Isaac | 0.2 m/s | 5–21 % | 0.04 m | 18° | 0.06 m |
| B2 | Isaac | 0.3 m/s | 28–80 % | 0.10 m | 20° | 0.05 m |
| B2 | Isaac | 0.4 m/s | 40–90 % | 0.16 m | 16° | 0.10 m |

Each row gives the lowest and highest of the four directions, and the worst drift, turn and movement after the stop
([probe/](probe/)).

- **Go2: yes, at 0.3 m/s.** It covers 87–98 % of the commanded distance in every direction and simulator.
- **A1: yes, but only at 0.4 m/s.** At 0.2 m/s it stepped left just 6 % of the distance; at 0.4 m/s it covers at least
  66 % in every direction.
- **B2: no.** At 0.4 m/s, the most its policy accepts sideways, it stands still on MuJoCo when told to go left
  (5 % of the distance), and it turns by up to 16°. A sidestep could strand it short of the goal, so it stays off and
  the B2 is not in the round.

## Rules, fixed before the round

[run_all.sh](run_all.sh) runs the 37 missions in [cells.txt](cells.txt) with `sidestep.patch`. They are the goals of
the earlier rounds, so each has a recorded run to compare with: the same checker and terrain friction, sidestep off.

| Missions | Compared with |
|---|---|
| Hills on Gazebo | goal-arrival round, corrected version |
| Hills on MuJoCo | [heightfield round](../r12-heightfield-feet-2027-01-01/README.md), which corrects how feet stand on MuJoCo's hills |
| Hills on Isaac | [terrain friction round](../r12-isaac-terrain-friction-2027-01-01/README.md), with friction |

The MuJoCo row changed on January 1, before any sidestep mission ran: the ground there is corrected first. The numbers
below are from the rounds before that correction. The results will give the new baseline.

The recorded runs pass 32 of the 37. All five misses are robots that reached the second goal by their own estimate and
stood 0.252–0.328 m from it:

| Robot | MuJoCo | Gazebo | Isaac |
|---|---|---|---|
| Go2 | 11 of 11 | 8 of 11 (seeds 3, 6, 8) | 3 of 3 |
| A1 | 5 of 6 (seed 2) | – | 5 of 6 (seed 2) |

1. A mission passes when both goals are reached within 0.25 m of the true position and the cancelled goal stops
   within 1.0 s. Every run counts.
2. A robot keeps the sidestep if more of its missions pass in total and none of its simulators passes fewer.
3. Otherwise each lost mission is repeated three times with each setting, and the sidestep stays only if it passes at
   least as many of those repeats and the robot's total is higher.
4. The round is valid for a robot only if the sidestep was used: [sidesteps.py](sidesteps.py) counts the sideways
   commands in the recorded bags. A fall during a sidestep counts as a failure of the sidestep, whatever the total.

The baselines were recorded earlier, not side by side, so a gain of one mission may be scatter. The results will say
so where it applies.

## Results

37 missions on January 2, each against the recorded run with the same goals ([reports/](reports/)). With
MuJoCo's corrected ground the recorded runs pass 31 of the 37, not 32. Passes by rule 1:

| Robot | MuJoCo | Gazebo | Isaac | Total |
|---|---|---|---|---|
| Go2, before | 11 of 11 | 8 of 11 | 3 of 3 | 22 of 25 |
| Go2, sidestep | 11 of 11 | 11 of 11 | 3 of 3 | **25 of 25** |
| A1, before | 4 of 6 | – | 5 of 6 | 9 of 12 |
| A1, sidestep | 5 of 6 | – | 6 of 6 | **11 of 12** |

Rule 2 is met for both robots, so nothing was repeated. Rule 4 is met too: 36 of the 37 missions had sideways commands, and no
robot fell.

Distance from the second goal by true position, median and largest, of the missions that ended there:

| Robot | Simulator | Before | Sidestep |
|---|---|---|---|
| Go2 | MuJoCo | 0.14, 0.21 m | 0.13, 0.24 m |
| Go2 | Gazebo | 0.15, 0.33 m | 0.11, 0.18 m |
| Go2 | Isaac | 0.13, 0.21 m | 0.07, 0.16 m |
| A1 | MuJoCo | 0.09, 0.21 m | 0.17, 0.20 m |
| A1 | Isaac | 0.13, 0.31 m | 0.11, 0.19 m |

- **The misses it was written for are gone.** Three Go2 missions on Gazebo and one A1 mission on Isaac used to end 0.25–0.33 m
  from the second goal. They now end 0.08–0.18 m from it.
- **On MuJoCo it did not bring the robots closer.** Their misses there had another cause. The A1's two gains and its one loss
  on MuJoCo are all goals given up after "collision ahead" stops, before a sidestep could start. They say nothing about the
  sidestep. Without them the A1 still gains its Isaac mission.
- **The lost mission** (25° map, seed 3) passed a block with 0.10 m between its outline and the block, and was stopped 0.41 m from the first
  goal. [Wider route clearance](../r12-a1-route-clearance-2027-01-01/README.md) is the next round for the A1.

The baselines are single runs from earlier days, so a difference of one mission can be scatter.
