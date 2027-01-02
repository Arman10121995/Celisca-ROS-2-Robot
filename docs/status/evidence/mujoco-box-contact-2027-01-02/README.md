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
- Feet up to about 3 cm thick can sink into a raised mesh floor under the
  robot's weight (next section).

## Native MuJoCo plant

The native plant (`native_asset_display.py`) had more faults than the bridge:

- MuJoCo 3.17.0 drops flexes without a message when one model is attached to
  another. So no robot of any shape touched a mesh wall, a piece of mesh
  furniture or a raised mesh floor.
- Preparing a mesh world turns off one side of the contact settings of its
  plain shapes. Barkour v0 (its feet) and Cassie in their original models
  then did not touch the ground plane either.

`world_collision.attach_world` now copies the flexes and restores those
settings, and boxes get their twins. The task code ignores the twins when it
counts collision shapes, plans or computes footprints.

[native_robots.py](native_robots.py) holds each floating robot in its home
pose with stiff joints, sets it down and reads its lowest point after 1 s
([output](native_robots.txt)):

| 48 native robots | Before | Now |
|---|---|---|
| Raised mesh floor: not held | 48 | 2 |
| Ground plane of a mesh world: not held | 2 | 0 |

The two that still go through are `policy_playground_g1` and
`policy_playground_berkeley_humanoid`. Six more stay up but sink 4 to 11 cm
deeper than on the plane: `policy_unitree_h1`, `policy_unitree_h1_2`,
`menagerie_berkeley_humanoid`, both Adam Lite models and `menagerie_flybody`.
The rest sink at most 1.2 cm deeper. All 282 robot boxes match their twins to
1e-8 m.

In the "before" column of the output two robots are not near -3 m: they fell
to the ground plane within 0.8 s and had bounced up again after 1 s.

Every installed mesh world has a ground plane, so robots stood on that
before. What they missed were walls, furniture and raised floors. No recorded
run used the native plant in a mesh world.

## Earlier results

No recorded result depended on this. In mesh worlds on MuJoCo, the support
matrix holds navigation of Bumperbot and LabBot, whose only boxes are small
sensor housings, cleaning by Oomwoo, which has none, and arm checks of Molar
HRI, which has a box base but does not drive in them.

## Repeat

`box_floor.py`, `box_wall.py` and `box_memory.py` take map names; the output
is in [results.txt](results.txt). `native_robots.py` takes robot names. The
unit tests are
[test_world_box_twins.py](../../../../src/robot_lab_mujoco/test/test_world_box_twins.py)
and
[test_native_mesh_world.py](../../../../src/robot_lab_mujoco/test/test_native_mesh_world.py).
