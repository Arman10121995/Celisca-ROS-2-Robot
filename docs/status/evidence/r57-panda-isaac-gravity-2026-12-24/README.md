# Panda on Isaac with gravity compensation (R5.7, 2026-12-24)

The URDF Panda (`asset_franka_panda_panda`) now sets
`isaac_native_gravity_compensation: true`, as the FER already did. PhysX then
carries the arm's weight, as Franka's own controller does. Before this, the
arm hung below its references, placed parts up to 6.7 mm off, and did not
settle at Home within the 60 s limit.

**Pass criteria** (unchanged): repeated moves end within 10 mm and 5 degrees
of the target by simulator truth. Single moves pass the pick-place node's own
stage checks. `home_reached` reports whether the arm settled at Home first.

Isaac, Display mode, direct plan, simulator truth, 2026-12-24:

| Case | Moves | Worst error, before | Worst error, now | Home reached, before | Now |
|---|---:|---|---|---|---|
| Cube, targets up to 80 mm off centre | 10/10 | 5.9 mm, 0.30 deg | 0.4 mm, 0.25 deg | no | yes |
| Off-centre part, up to 50 mm | 10/10 | 6.7 mm, 0.92 deg | 0.6 mm, 0.18 deg | no | yes |
| Can on its side | 1/1 | passed 3/3 | passed | no | yes |
| Stepped mesh foot | 1/1 | passed | passed | not recorded | yes |
| Arch mesh foot | 1/1 | passed | passed | not recorded | yes |

"Before" values come from the receipts of the
[repeated placements](../r57-repeat-offcentre-2026-12-24/README.md), the
[can](../r57-can-side-2026-12-24/README.md) and the
[mesh-foot camera task](../r57-workcell-rgbd-2026-12-18/README.md). The
mesh-foot runs used the camera then and simulator truth now, so they show
only that both still pass.

**Limits:** one round and one seed per case. Only Isaac changed; the other
simulators do not read this setting. No GUI, camera or MoveIt run was repeated.

Reproduce with `bash run_all.sh cube offset can_side mesh arch`.
