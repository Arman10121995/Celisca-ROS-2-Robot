# Hill missions: free the cells under the robot

**Status: run on December 27 and adopted.** 15 of 30 missions passed with clearing and 8 of 30 without
([result](../repeats-2026-12-29/README.md#hill-costmap-decision)). The rules below were fixed before any result.

## Why robots stop for "collision ahead"

Eight recent hill missions ended with an aborted goal. For each I placed the robot's footprint, at the pose Nav2 itself
uses, on the saved map:

- In six of them the footprint already overlapped a blocked cell of the map. The estimate is a few centimetres off, or
  the robot walked closer to an obstacle than planned. The controller and all three recovery moves then refuse to move,
  because each of them starts from a pose that counts as a collision.
- In two (both the B2 on Isaac) the robot had 0.14 m or more of room but pointed at the obstacle. The cause of this kind
  is not known yet.

## The change

On generated terrain the saved map is a layer of the local costmap, and the static layer's own
`footprint_clearing_enabled` had no effect in the test below. An added obstacle layer without any sensor clears the cells
under the footprint instead. It sits between the map and the lidar layer, so an obstacle the lidar sees is still marked.
It is used in the local and the planner's costmap, only on generated terrain and only with
`terrain_footprint_clearing:=true`.

In a test with real Nav2 costmap nodes the blocked cells under the robot went from 5 to 0 (local) and from 8 to 0
(planner). Cells elsewhere stayed the same.

Limit: in the planner's costmap, which does not move with the robot, cleared cells stay free after the robot leaves.

## The round

[run_round.sh](run_round.sh) drives the ten goal pairs of [cells.txt](cells.txt) three times each without and with the
layer, in turn: 60 missions. Eight pairs were aborted before; two passed and check that nothing gets worse. The planned
path and the local costmap are recorded as well, to find the cause of the second kind.

A mission passes under the unchanged limits: every goal reached, at most 0.30 m from the goal in simulator truth, stop
within 1.0 s.

The layer becomes the default on generated terrain if all of these hold:

- fewer aborted goals with it than without it over the eight pairs that aborted before;
- at least as many passed missions with it, over all ten pairs;
- no more falls than without it;
- the median of the least room between the robot's true footprint and the blocked cells of the map is at most 0.05 m
  smaller than without it. The reports record no contacts, so this stands in for them.

Otherwise it stays an option. [table.py](table.py) prints all of these numbers.
