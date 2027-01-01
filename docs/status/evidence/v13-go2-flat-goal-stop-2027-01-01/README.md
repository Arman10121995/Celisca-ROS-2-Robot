# Go2: stop nearer to flat goals

**Date:** January 1, 2027. **Status:** adopted. 16 of 17 missions pass, 14 before.

## Why

Since the Go2 [turns towards its route first](../v13-go2-turn-first-2027-01-01/README.md#results), no flat mission is
aborted. Three of 14 still fail, all on Gazebo: they end 0.28 to 0.30 m from the second goal, and the limit is 0.25 m.

In all 14 missions the robot stopped 0.12 to 0.16 m from the second goal by its own estimate. Its goal tolerance is
0.15 m, and Nav2's goal checker stops a robot as soon as it enters that. The localization error, up to about 0.15 m here,
adds to it.

On hills the lab's [closest-approach checker](../r12-goal-arrival-2027-01-01/README.md) lets a robot walk on inside the
tolerance. The Go2 on Gazebo then usually stopped 0.04 to 0.05 m from the end of its path.

## Change

[goal_stop.patch](goal_stop.patch) gives the Go2 that checker on flat floors too. One correction is needed for robots
that turn on the spot. Nav2's path follower turns to the goal heading once the robot is within the distance that the
goal checker reports. With 0.15 m the robot would turn there instead of walking on. The checker now reports the 0.05 m
at which an approach ends. Robots that only walk curves, as on hills, do not use that distance.

The goal tolerance stays at 0.15 m.

## Round

[run_all.sh](run_all.sh) drives the 17 goals in [cells.txt](cells.txt) before and after the patch. They are the 14 goals of
the turn-first round and the three MuJoCo goals on Gazebo too, which that round did not drive. Rules, fixed before
the round:

1. A mission passes if the mission script passes it, both goals are reached within 0.25 m of truth and the cancelled
   drive stops in less than 1.0 s.
2. The checker stays only if more missions pass in total and no simulator passes fewer than before.
3. If a simulator passes fewer, its lost missions are repeated three times with each setting. The checker then stays only
   if they pass at least as often with it.
4. All runs count. If the log of an "after" mission shows no closest-approach stop, the second half is invalid.

## Results

January 1, 2027. All 34 missions ran ([reports](reports/)). Passed missions:

| Simulator | Missions | Before | After |
|---|---|---|---|
| Gazebo | 11 | 8 | 10 |
| MuJoCo | 3 | 3 | 3 |
| Isaac | 3 | 3 | 3 |
| **Total** | **17** | **14** | **16** |

By rule 2 the checker stays.

- **The robot ends nearer to the second goal.** The median true error there fell from 0.20 m to 0.10 m.
- **Gained:** Gazebo 4 and 5. **Lost:** none.
- **Still failing:** Gazebo 1, in both halves. Its second goal is beside a block. The follower reports "collision
  ahead" there until Nav2 gives up, with the robot 0.32 m from the goal. Its own estimate was 0.14 m off at that point.
- **More collision stops near goals.** The eleven Gazebo missions logged 42 "collision ahead" lines after the change
  and 27 before. Walking on brings the robot nearer to blocks beside the goal. Only Gazebo 1 was aborted, in either half.
- **The second half is valid (rule 4).** Every "after" log shows at least one closest-approach stop.

