# PX4 Iris in the installed worlds on MuJoCo (V5, January 2, 2027)

Until now the Iris has flown on MuJoCo only in the aerial course and over the
two generated terrains. This round flies it once in each other installed world
that has a MuJoCo scene, 28 in all. Twelve of these worlds use triangle
meshes, where box-shaped parts such as the drone's body fell through the floor
until [January 2](../mujoco-box-contact-2027-01-02/README.md).

## Goals

[goals.json](goals.json) was written by
[world_flight_probe.py](../../../../scripts/world_flight_probe.py) before any
flight, from the static collision scenes alone:

- The start is the map's `flight_spawn`, or its robot spawn if it has none.
- The goal is 2 to 6 m away and 1.5 m above the floor, as far as the world allows.
  It needs 0.9 m of free space, a level floor below and a route the lab's planner finds.
- At that distance, a goal behind an obstacle is preferred. Seven worlds have one:
  `nav_obstacle`, `nav_maze`, `terrain_stairs`, `terrain_stairs_low`,
  `mobile_fetch_lab_rooms`, `warehouse_demo` and `residential_demo`.

The MuJoCo scene has its floor at the same height as the goal file at all 56 places.

Not flown:

| World | Reason |
|---|---|
| `celisca_floor_1_furniture` | Less than 0.7 m of free space 1.5 m above the spawn |
| `celisca_floor_2_detailed` | No goal meets the conditions |
| `terrain_heightfield` | The drone starts on a pad there, which the launch file does not yet pass on for the Iris; it follows after this round |
| `aerial_moving*` | No MuJoCo scene |
| The other five `mobile_fetch_lab_*` worlds | Same rooms as the two that are flown, with other objects |

## Rules, fixed before the round

Each world is flown once: takeoff check, takeoff, planned route, landing under
the goal. Poses come from the simulator. A flight passes if all of these hold:

1. The takeoff check is clear. It is never bypassed.
2. The drone reaches the goal and the landing is confirmed.
3. It lands within 0.5 m of the goal, at its standing height within 5 cm, and tilted by at most 5°.
4. Between takeoff and landing its centre stays at least 0.41 m from the static
   geometry. That is the distance from the centre to the tip of a rotor.

Every failure is traced. A repeat does not replace the first result.

## Results

Pending.
