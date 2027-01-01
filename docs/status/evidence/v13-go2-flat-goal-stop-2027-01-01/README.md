# Go2: stop nearer to flat goals

**Date:** January 1, 2027. **Status:** patch written and syntax-checked; its round is queued.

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

Results: pending.
