# I3 / R14.1: the BlueROV2 Heavy licence resolved, and the ROV qualified on Gazebo (December 9, 2026)

**Status: implemented, experimental.**

- **Licence.** The licence question that kept the BlueROV2 Heavy local is
  resolved. Its meshes now come from an MIT source that ships LICENSE files.
- **Qualification.** The vehicle passed the lab ROV probe 3/3 on Gazebo,
  with strafe and descent phases added.

## Licence

| Part | Source | Licence evidence |
|---|---|---|
| SDF topology, masses, inertias, hydrodynamic and thruster coefficients | `clydemcqueen/bluerov2_gz` at `4451a5d1` | `package.xml` declares MIT (Clyde McQueen); no LICENSE file in the repository, as of its latest commit (November 20, 2026) |
| Hull and T200 propeller meshes | `Robotic-Decision-Making-Lab/blue` at `812fea60` | MIT, with `LICENSE` at the root and in `blue_description/` (Copyright (c) 2022 Evan Palmer) |

**Why the second source is the same model.**

- **Authorship.** `bluerov2_gz`'s Heavy model names Evan Palmer as its
  author (`model.config`). His `blue` repository publishes the same meshes
  under MIT.
- **Identical geometry.** The two copies differ as files, but all three meshes
  have identical vertex positions:
  - hull: 83,840 vertices;
  - propellers: 1,914 and 1,785 vertices;
  - maximum difference 0.0;
  - identical scene matrices;
  - trimesh shows the same counts, bounds and area.

**What changed.**

- **Provisioning.** `scripts/provision_robot_counterparts.py --robot
  bluerov2_heavy` now does the swap, through
  `robot_lab_utils.bluerov_source.use_mit_meshes`. It:
  - checks out the pinned `blue` meshes;
  - requires the MIT text in their LICENSE file;
  - refuses to continue unless each mesh matches the original's geometry;
  - points the installed description at the MIT copies.

  The receipt (`integration.json`, `mit_meshes`) records the LICENSE hash,
  the per-mesh geometry check and the new mesh hashes.
- **Catalogue.** The source catalogue
  (`docs/status/asset-sources-2026-10-05.yaml`) lists `blue_description_vendor`
  and records the resolution on `bluerov2_vendor`.
- **Licence scan.** `scripts/external_source_licenses.py` resolves the new
  source as MIT from its own files.
- **Installed profile.** It drops `source_license_review_required`. The
  installed model is
  `external_assets/models/asset_bluerov2_heavy/1d807e29…`.
- **Physics unchanged.** The mesh swap changes no physics: collision volume,
  inertias and coefficients come from the SDF.
- **Tests.** `test_bluerov_mit_meshes.py`: identical geometry in another
  vertex order is swapped; a 1 cm difference is refused.

**Remaining note.** The SDF's own MIT grant is its `package.xml`
declaration. That is the standard ROS licence field, but the repository has
no LICENSE text. A LICENSE file upstream would close that formally. Asking
for one is an outward action I did not take.

## Qualification on Gazebo (`run_round.sh`)

**Protocol.** Three runs in `marine_tank`. The lab ROV probe drives through
the marine case runner (`run_case.py`), with these phases:

1. hold 12 s;
2. surge 0.2 m/s for 10 s, then settle;
3. yaw 0.3 rad/s for 6 s, then hold;
4. **strafe** 0.15 m/s for 8 s, then settle;
5. **descend** 0.1 m/s for 8 s, then settle;
6. a 0.1 m/s current for 15 s;
7. operator loss.

| Phase | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| Hold drift (horizontal / depth) | 0.000 / 0.010 m | 0.000 / 0.009 m | 0.000 / 0.005 m |
| Surge 10 s | 1.229 m | 1.227 m | 1.229 m |
| Yaw 6 s | 1.197 rad | 1.196 rad | 1.194 rad |
| Strafe 8 s | 0.780 m | 0.785 m | 0.784 m |
| Descent 8 s | 0.621 m | 0.620 m | 0.616 m |
| Operator loss | disarmed, thrust zero | disarmed | disarmed |

**Reading.**

- **Every axis responds.** The three runs agree to within 5 mm and 0.003 rad.
- **Coasting.** The ROV coasts after each command: 0.6 rad after the yaw,
  and 0.18 m deeper during the settle after the descent.
- **After operator loss** the disarmed vehicle rises (0.93 m in run 1). The
  source model is positively buoyant.
- **The current phase tested nothing.** The source Hydrodynamics plugin has
  no current setting (the lab ROV's has `default_current`), so the
  `/ocean_current` input did not act on this vehicle: drift was 0.000 m.
  Current response is not qualified.
- **Clean shutdown.** No launch process was left behind (`leftover-pids.txt`
  empty).

## Limits

- **Gazebo only.** The asset is a Fortress plant; the other backends do not
  run it.
- **Missions.** No current response and no saved-map or route mission.
  ArduSub firmware is not run; the lab allocator replaces it.
- **Three runs, one world.**

## Files

- **Scripts.** `rov_probe.py`, the November 14 probe with strafe and
  descent added; `run_case.py` and `run_round.sh`.
- **Results.** `gazebo-<n>-result.json`, and `integration.json`, the
  provisioning receipt.
- **Runtime.** Logs and traces are on the SSD under
  `robot_lab_runtime/v7-bluerov2-20261209`. Their hashes, with the installed
  model's, are in `runtime-sha256.txt`.
