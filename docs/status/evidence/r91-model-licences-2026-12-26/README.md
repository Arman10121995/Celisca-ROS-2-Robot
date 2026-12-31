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

- **Second pass, December 31:** the models still open were compared with the
  full histories of eight repositories, seven of them new
  ([factory_sources.json](factory_sources.json)).

The scripts are in [tools/](tools/).

## Robots (`robot_assets` 24b61c71)

| Robot | Meshes traced to | Licence and where it is stated | Redistribution |
|---|---|---|---|
| ANYmal B | ANYbotics/anymal_b_simple_description `988b5df2`, 10 of 10 | BSD-3-Clause, LICENSE file | Allowed with the notice |
| YuMi | OrebroUniversity/yumi `fb7f57df`, 20 of 20 | BSD-2-Clause, `license.dat` | Allowed with the notice |
| EVE R3 | the lab's copy of Halodi's own models `ba9e7c8c`, all 16 OBJ meshes and 32 textures; the 16 material files differ | Apache-2.0, `License.md` and the URDF header | Allowed with the notice |
| KUKA iiwa | bulletphysics/bullet3 `d3afe761`, 28 of 28 (not the repository the dataset names, 0 of 28) | URDF header BSD-2-Clause (Örebro University, 2015); Bullet's own licence is zlib; the mesh folder states none | URDF allowed with the notice; mesh terms rest on Bullet's root licence |
| UR5, UR10 | example-robot-data history `039e41e3`, 14 of 14 each. Collision meshes are byte-identical to ros-industrial/universal_robot `06d8b9e2`; the visual meshes have identical vertices | BSD-3-Clause, `ur_description/LICENSE` since April 2025 (`82cc04e`); no copyright line | Allowed with that text, see below |
| Kinova Jaco | example-robot-data history `039e41e3`, 13 of 13. 11 share about 79–100 % of their vertices with Kinovarobotics/kinova-ros `924781d3` | BSD in kinova-ros (LICENSE file) | Allowed with the notice. `jaco_front_hatch_support_v2.dae` and `jaco_mounting_block.dae` rest on example-robot-data's root licence, see below |
| Franka Panda | gym-ignition-models `dcd5d292`, 20 of 20. The 10 collision meshes are also in franka_ros | Visual meshes: LGPL 2.1 or later (that repository's README). Collision meshes: Apache-2.0 (franka_ros) | Allowed under those terms. The lab's Apache-2.0 `franka_description` 2.9.0 avoids the LGPL |
| PR2 | PR2/pr2_common `6f969937`, 116 of 116 | BSD, `package.xml` tag; the only source file of that package with a header has BSD-3-Clause, "Copyright (c) 2008, Willow Garage, Inc." | No licence file, see below |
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
| Hospital | all except one settings file of `HOSPI`, of 1002 | 37 models from AWS RoboMaker: MIT-0. 62 models by Open Robotics on Gazebo Fuel, every file equal to a published version: 61 CC BY 4.0, `Male visitor` CC0 | Resolved. `HOSPI` is Open-RMF's `HospitalRobot`: Apache-2.0 |
| Factory | 199 of 204 | Gazebo model database: CC BY 3.0. `part1` to `part4` on Gazebo Fuel: CC BY 4.0. ARIAC 2018 (GEAR): Apache-2.0. TurtleBot3: Apache-2.0 | Resolved except the two world files; three `model.sdf` files are edited copies |
| Experiment rooms, dynamic world | 0 of 29 | Made by the dataset's author | **No licence** |

The dataset's author states no licence for the world files they wrote
themselves, so the unmatched world files have none either.

The other Gazebo sets do have licence files: `gazebo_classic_models` CC BY 3.0
(the lab uses only `coke_can`; attribution required), `servicesim_models`
Apache-2.0 and `gazebo_examples` Apache-2.0.

### The models traced on December 31

**Factory.** All `*_ariac` models come from the ARIAC 2018 competition software
(GEAR) of the Open Source Robotics Foundation. That includes the ten models
that were not traced before: the closed box, two conveyor belts, three drone
models and four shipping containers. The original Bitbucket repository is
gone; the copy used here is dgerod/ariac-2018_gear `812c23ff`, with the full
history. Its LICENSE file states Apache-2.0, "Copyright 2016 Open Source
Robotics Foundation", and so does the package that holds the models. This also
settles the models that had matched NIST's later ARIAC repository, whose
package tags differ from branch to branch: they were already in this one,
except one file of `workcell`.
`part1` to `part4` are published under both Apache-2.0 and CC BY 4.0.

Five factory files have no equal: the two world files, and the `model.sdf` of
the tall conveyor belt, the gasket and the pulley. Those three differ from the
ARIAC files in their collision shapes.

**`HOSPI`.** Open-RMF publishes the same robot as `HospitalRobot`
(osrf/rmf_demos, added on September 15, 2020, commit `4da9d6e0`). Six of the 14
files are equal. Seven more are equal once the name is replaced and
line endings and leading spaces are ignored. Only `model.sdf` differs in
content: Open-RMF added drive settings. That repository's LICENSE file and
package tag state Apache-2.0.

**Two Kinova meshes.** The oldest public copy found is in example-robot-data,
added on October 28, 2019 (`7cadd0a5`). They are not in Kinova's own
repositories or in five other Jaco and Husky ones. The package was tagged
`BSD` then. Since 2020 it has a LICENSE file: BSD-2-Clause, LAAS-CNRS,
University of Edinburgh and INRIA, "unless otherwise stated in individual
files". The two files state nothing. Who drew them is not recorded.

**UR5, UR10 and PR2.** They had been recorded with a `BSD` tag and no text.
ros-industrial/universal_robot added the BSD-3-Clause text to `ur_description`
in April 2025. It names no copyright holder, and it covers the current branch:
13 of the 14 collision meshes are there unchanged, the base of the UR5 only in
the history. Universal Robots' own ROS 2 package states BSD-3-Clause too.
Its separate terms apply to its newer arms (UR8 long, UR15,
UR18, UR20 and UR30), not to these two. For the PR2, the test program in
`pr2_description` carries the full BSD-3-Clause text. That supports the
package's `BSD` tag but does not name the meshes. Ginger still has the tag only.

## What this leaves open

1. **Fetch:** its licence excludes commercial use. Whether to keep it is the
   project owner's decision.
2. **Experiment rooms and dynamic world:** do not redistribute them without
   the author's permission.
3. **Robonaut 2 and Valkyrie:** NASA's original licence text cannot be checked.
4. **Ginger and PR2:** Ginger has only a `BSD` tag, without a licence text or a
   copyright line to reproduce. The PR2 has the text in one source file, not
   for the whole package.
5. **World files:** the dataset's author states no licence for the world files
   of the small house, bookstore, office and factory. The models in them are
   traced.
