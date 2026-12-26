# Where the imported models come from and what their licences allow

December 26, 2026 (R9.1). Two imported datasets have no licence of their own:
`robot_assets` and `gazebo_world_dataset`. Each only collects models made by
others. This report traces their files to the repositories they were copied
from and records the licence stated there. No simulator was run.

This is a record of what the sources state, not legal advice. Nothing here
changes what the lab redistributes: the models stay in the external store and
are not part of this repository.

## Method

- **Robot meshes:** the git blob hash of each mesh was compared with the
  files of the candidate repository, including its history where needed. Equal
  hashes mean byte-identical files.
- **UR and Kinova visual meshes:** these are not byte-identical to the makers'
  files, so the vertex positions were compared as well.
- **World models:** every file in the archives was hashed and compared with
  the full history of nine public repositories. Models with more than half
  their files unmatched were then looked up by name on Gazebo Fuel
  ([world_models.json](world_models.json)), and their files compared with the
  published versions there, ignoring Windows line endings
  ([hospital_fuel.json](hospital_fuel.json), [factory_fuel.json](factory_fuel.json)).

The scripts are in [tools/](tools/).

## Robots (`robot_assets` 24b61c71)

| Robot | Meshes traced to | Licence and where it is stated | Redistribution |
|---|---|---|---|
| ANYmal B | ANYbotics/anymal_b_simple_description `988b5df2`, 10 of 10 | BSD-3-Clause, LICENSE file | Allowed with the notice |
| YuMi | OrebroUniversity/yumi `fb7f57df`, 20 of 20 | BSD-2-Clause, `license.dat` | Allowed with the notice |
| EVE R3 | the lab's copy of Halodi's own models `ba9e7c8c`, all 16 OBJ meshes and 32 textures; the 16 material files differ | Apache-2.0, `License.md` and the URDF header | Allowed with the notice |
| KUKA iiwa | bulletphysics/bullet3 `d3afe761`, 28 of 28 (not the repository the dataset names, 0 of 28) | URDF header BSD-2-Clause (Örebro University, 2015); Bullet's own licence is zlib; the mesh folder states none | URDF allowed with the notice; mesh terms rest on Bullet's root licence |
| UR5, UR10 | example-robot-data history `039e41e3`, 14 of 14 each. Collision meshes are byte-identical to ros-industrial/universal_robot `06d8b9e2`; the visual meshes have identical vertices | BSD, `package.xml` tag only | Licence text missing |
| Kinova Jaco | example-robot-data history `039e41e3`, 13 of 13. 11 share about 79–100 % of their vertices with Kinovarobotics/kinova-ros `924781d3` | BSD in kinova-ros (LICENSE file) | Two meshes unresolved: `jaco_front_hatch_support_v2.dae`, `jaco_mounting_block.dae` |
| Franka Panda | gym-ignition-models `dcd5d292`, 20 of 20. The 10 collision meshes are also in franka_ros | Visual meshes: LGPL 2.1 or later (that repository's README). Collision meshes: Apache-2.0 (franka_ros) | Allowed under those terms. The lab's Apache-2.0 `franka_description` 2.9.0 avoids the LGPL |
| PR2 | PR2/pr2_common `6f969937`, 116 of 116 | BSD, `package.xml` tag only | Licence text missing |
| Ginger | Rayckey/GingerURDF `6a1307cd`, 50 of 50 | BSD, `package.xml` tag only | Licence text missing |
| NASA Robonaut 2, Valkyrie | gkjohnson/nasa-urdf-robots `1f89ecba`, 76 of 76 and 113 of 113 | Its README says NASA-1.3, "the same license as their original sources". NASA's own repositories are no longer public, so the original text could not be read | Not confirmed at the source |
| **Fetch** | ZebraDevs/fetch_ros `d22b98f6`, 49 of 49 | **CC BY-NC-SA 4.0** since July 2019 (`package.xml`); before that CC BY-NC-ND 4.0 | **Non-commercial only** |

## Husky

The revision the lab uses (`729f8aa4`) has no licence file. The maker's
`noetic-devel` branch does: BSD-3-Clause, "Copyright 2021 Clearpath Robotics
Inc." All 21 meshes of the lab's revision are byte-identical there.
**Resolved: BSD-3-Clause**, allowed with that notice.

## World models (`gazebo_world_dataset` 9d26e1f4)

| World | Files matched | Sources | State |
|---|---|---|---|
| Small house | 395 of 396 | AWS RoboMaker small house: MIT-0 | Resolved except one world file |
| Bookstore | 204 of 205 | AWS RoboMaker bookstore: MIT-0; TurtleBot3 models: Apache-2.0 | Resolved except one world file |
| Office | 228 of 229 | OSRF ServiceSim: Apache-2.0 | Resolved except one world file |
| Hospital | all except the 14 of `HOSPI`, of 1002 | 37 models from AWS RoboMaker: MIT-0. 62 models by Open Robotics on Gazebo Fuel, every file equal to a published version: 61 CC BY 4.0, `Male visitor` CC0 | Resolved except `HOSPI` (author Roselle Carmen, Open Robotics; not found on Fuel) |
| Factory | 159 of 204 | Gazebo model database: CC BY 3.0. `part1` to `part4` on Gazebo Fuel: CC BY 4.0. NIST ARIAC: mixed (package tags Apache 2.0, BSD or TODO, depending on the branch). TurtleBot3: Apache-2.0 | 10 models not traced |
| Experiment rooms, dynamic world | 0 of 29 | Made by the dataset's author | **No licence** |

The dataset's author states no licence for the world files they wrote
themselves, so the unmatched world files have none either.

The other Gazebo sets do have licence files: `gazebo_classic_models` CC BY 3.0
(the lab uses only `coke_can`; attribution required), `servicesim_models`
Apache-2.0 and `gazebo_examples` Apache-2.0.

## What this leaves open

1. **Fetch:** its licence excludes commercial use. Whether to keep it is the
   project owner's decision.
2. **Experiment rooms and dynamic world:** do not redistribute them without
   the author's permission.
3. **Robonaut 2 and Valkyrie:** NASA's original licence text cannot be checked.
4. **UR5, UR10, PR2 and Ginger:** only a `BSD` tag, without a licence text or a
   copyright line to reproduce.
5. **Hospital and factory:** `HOSPI` and 10 factory models (conveyor belts,
   shipping containers, drones and the closed box) are not traced. The factory
   models that match NIST ARIAC need their terms checked one by one.
