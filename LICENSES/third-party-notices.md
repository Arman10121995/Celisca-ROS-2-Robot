# Third-Party Notices

Documentation reviewed October 8, 2026; exact source stages are in the current checkpoint.
The installed robot/world extensions retain upstream sources and model-specific
notices on SSD. See the [pinned source snapshot](../docs/status/asset-sources-2026-10-05.yaml),
[extension guide](../docs/ASSET_EXTENSION_GUIDE.md) and
[current status](../docs/status/CURRENT_STATUS.md). Remaining per-model terms,
redistribution review and clean-host reproduction stay R9.1; installation or
successful control does not establish blanket license compatibility.

The top-level MIT license does not relicense third-party code, policies or
assets. Attribution is restored after the 2026-10-02 audit found that a generated
inventory had removed the robot asset notices. Dependency discovery is not a
complete license verification; the October 1 report records 152 pending entries.

## Robot and collision assets

| Asset | Source / local license | Status |
|---|---|---|
| Unitree descriptions in Awesome-URDFs | `src/robot_lab_robots/_upstream/Awesome-URDFs/LICENSE` | BSD 3-Clause; original Unitree Robotics notice retained |
| Berkeley-Humanoid-Lite software | [upstream](https://github.com/HybridRobotics/Berkeley-Humanoid-Lite), `src/robot_lab_robots/_upstream/Berkeley-Humanoid-Lite/LICENCE` | MIT; Berkeley Humanoid Lite Project Developers notice retained |
| Berkeley-Humanoid-Lite-Assets | `src/robot_lab_robots/_upstream/Berkeley-Humanoid-Lite-Assets/LICENCE`; the lab copy in `src/robot_lab_robots/berkeley_humanoid_lite/` carries the same LICENCE and a NOTICE.md | Attribution-ShareAlike 4.0 International; asset terms retained. Meshes, MJCF, USD and SCAD are byte-identical; the two URDFs are adapted, and redistributed adaptations stay CC BY-SA 4.0 |
| legacy_humanoid_import | `src/robot_lab_robots/_upstream/legacy_humanoid_import/LICENSE` | Original provenance/license unresolved; this descriptive file does not establish redistribution permission |
| FUJI mecanum roller/hub meshes | [DaiGuard/fuji_mecanum](https://github.com/DaiGuard/fuji_mecanum), revision `646431a5e107448e0e2bdeeba4575db9aa3665ff` | MIT; copyright 2022 DaiGuard, license and unmodified meshes in `src/robot_lab_robots/holonomic_wheels/third_party/fuji_mecanum/` |
| PX4 FCU and upstream X500 simulation assets | [PX4-Autopilot v1.16.2](https://github.com/PX4/PX4-Autopilot/tree/v1.16.2), revision `54f0455ffcd755534539a7cf33a09a20bf71d29d` | BSD 3-Clause; copyright 2012–2023 PX4 Development Team. The SSD checkout retains its LICENSE and submodule notices; the runtime reads upstream X500 assets from that checkout. |
| Official Clearpath Husky description | [upstream pin](https://github.com/husky/husky/tree/729f8aa45ccd86fa33a05e07ef698c52c451cd9c) | Original source/models retained on SSD; package metadata declares BSD. The 50 N·m simulation envelope and added lab sensors/controllers are Robot Lab derivatives, not vendor hardware specifications. The maker's `noetic-devel` branch carries the BSD-3-Clause LICENSE (Copyright 2021 Clearpath Robotics Inc.); all 21 meshes used here are byte-identical there. |
| Robots from the `robot_assets` dataset | [traced sources and licences per robot](../docs/status/evidence/r91-model-licences-2026-12-26/README.md) | The dataset has no licence of its own. ANYmal B BSD-3-Clause; YuMi BSD-2-Clause; EVE R3 Apache-2.0; Panda visual meshes LGPL 2.1 or later; UR5 and UR10 BSD-3-Clause; PR2 and Ginger state only a BSD tag; Robonaut 2 and Valkyrie NASA-1.3, not confirmed at the source; **Fetch CC BY-NC-SA 4.0, non-commercial only**. Kept in the external store, not redistributed here. |
| Worlds from the `gazebo_world_dataset` | [traced sources per world](../docs/status/evidence/r91-model-licences-2026-12-26/README.md) | The dataset has no licence of its own. Small house and bookstore MIT-0 (AWS) and Apache-2.0 (TurtleBot3); office Apache-2.0 (ServiceSim); hospital CC BY 4.0 (Open Robotics, Gazebo Fuel; `Male visitor` CC0) and MIT-0 (AWS), `HOSPI` Apache-2.0 (Open-RMF); factory Apache-2.0 (OSRF ARIAC 2018, TurtleBot3) and CC BY 3.0 (Gazebo model database); the world files themselves state no licence; **experiment rooms and dynamic world have no licence**. Kept in the external store, not redistributed here. |
| Gazebo Classic `coke_can` | [osrf/gazebo_models](https://github.com/osrf/gazebo_models) | CC BY 3.0; Copyright 2012 Nathan Koenig |
| Unitree RL Gym G1/H1/H1_2 exact-model policy variants | [upstream pin](https://github.com/unitreerobotics/unitree_rl_gym/tree/276801e46c5d433564f24658bac64f254b7d2d4b) | Repository BSD-3-Clause LICENSE retained with checkpoint/config/model hashes on SSD. Three model-matched native controller variants are now installed experimentally. Model-specific asset terms remain separate; installation does not establish physical locomotion or blanket redistribution permission. |
| Shared geometry dependencies | [Rtree 1.4.1](https://pypi.org/project/rtree/1.4.1/) / [Shapely 2.1.2](https://pypi.org/project/shapely/2.1.2/) | Installed wheels, metadata, notices and bundled native-library terms remain in the SSD dependency directory; project and bundled-library terms remain separate from Robot Lab. |
| pymavlink 2.4.50 | [ArduPilot/pymavlink](https://github.com/ArduPilot/pymavlink) | Installed dependency metadata specifies LGPLv3; installed in the SSD venv. Dependency terms are separate from Robot Lab adapter code. |

Additional checkpoints and assets have model-specific provenance in their own
policy directories and evidence reports. Preserve those notices; this table
is not a claim that every external dependency has been audited.

## Software dependency inventory

The existing R9.1 discovery report is an inventory draft, not proof that all
versions, licenses, source URLs or redistribution terms are verified. Its
substring-based license inference and synthetic clean-host tests must be
replaced with actual upstream license/pin checks and executed reproduction
logs. No blanket license compatibility, commercial-use or clean-host claim is
made here. See `docs/status/audit-2026-10-02.md` and R9.1 in the current ledger.

## Humble RMF graph serializer correction

The extracted official Open-RMF graph-to-message serializer in
`src/robot_lab_utils/vendor/rmf_graph/` retains Copyright 2021 Open Source
Robotics Foundation and the Apache-2.0 license.
[Upstream pinned source](https://github.com/open-rmf/rmf_ros2/blob/58ca5211f20891bcb81a619974ee327d85cd12ba/rmf_traffic_ros2/src/rmf_traffic_ros2/convert_Graph.cpp)
and local SOURCE.json record the extraction and the exit-event/exit-orientation
corrections. A scoped library is loaded only by the Robot Lab RMF process;
this does not replace or relicense the installed SDK.
