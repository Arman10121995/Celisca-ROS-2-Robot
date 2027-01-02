# Boxes went through MuJoCo mesh worlds (January 2, 2027)

MuJoCo worlds built from meshes collide through rigid "flexes": one thin
triangle surface per mesh. MuJoCo finds contact between a **box** and a flex
triangle only at the box's corners and edges, within 1 mm of the surface. In
a 2 ms step a box moves past that layer, and then nothing holds it.

Robots with round or mesh-shaped bodies and wheels were never affected.

## Measured

| Test | Plain box | Cylinder | Box with the fix |
|---|---|---|---|
| Dropped 10 cm on the mesh floor, `small_warehouse` and `small_house`, 4 cm cube to 60 cm base: fell through | 54 of 54 | not run | 0 of 54 |
| Same, 2 cm thin plate | 18 of 18 | not run | **17 of 18** |
| Driven at mesh walls at 0.5 m/s, `small_warehouse`, `simple_box`, `small_house`: went through | 60 of 70 | 0 of 70 | 0 of 70 |
| Contact memory near the `celisca_floor_1` floor, nine boxes | 143 MB | 4 MB | 4 MB |

MuJoCo gives such a scene 14 MB of contact memory by default, so a plain box
there stopped the simulator with "out of memory". The floor of
`celisca_floor_1` held all boxes before and after. The step time is the same
with plain boxes, with the fix and with cylinders (2.5 ms at that floor).

## Fix

`world_collision.add_box_twins` gives every box of a robot or loose object an
invisible, massless convex mesh of the same shape. Only the twin touches the
world meshes; the box keeps all its other contacts. Worlds without meshes and
models without boxes compile exactly as before.

## Limits

- A 2 cm thin plate still falls through a mesh floor. Lay thin parts on a
  table or on a world with a plane floor.
- The native MuJoCo plant (`native_asset_display.py`) does not use the twins.
  Its task code counts the collision shapes of a part, so it needs a change of
  its own first.

## Earlier results

No recorded result depended on this. In mesh worlds on MuJoCo, the support
matrix holds navigation of Bumperbot and LabBot, whose only boxes are small
sensor housings, cleaning by Oomwoo, which has none, and arm checks of Molar
HRI, which has a box base but does not drive in them.

## Repeat

`box_floor.py`, `box_wall.py` and `box_memory.py` take map names; the output
is in [results.txt](results.txt). The unit test is
[test_world_box_twins.py](../../../../src/robot_lab_mujoco/test/test_world_box_twins.py).
