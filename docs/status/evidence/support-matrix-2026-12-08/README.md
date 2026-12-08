# R9.3: support matrix with the December 8 4WS round

`scripts/r9_3_index_missions.py docs/status/evidence/v3-4ws-maps-2026-12-08/mission-batch.yaml`
added 40 reports, so [runtime-evidence-index.yaml](../../runtime-evidence-index.yaml)
now holds 914 records. `scripts/r9_3_support_matrix.py --out-directory <this folder>`
then regenerated the matrix: **386 measured cells**, against 366 on
December 7.

**The new records.** The four-wheel-steering car in four patterns
(Ackermann, in-phase, crab and pivot) and the mecanum car ran on Gazebo,
MuJoCo, PyBullet and Isaac.

- **`nav_warehouse`, seed 1.** These 20 runs are the 20 new cells, all
  passing.
- **`nav_obstacle`, seed 2.** These 20 runs re-measure cells that were
  already in the matrix.

Details are in the [round](../v3-4ws-maps-2026-12-08/README.md).

**Not in this matrix.** The December 8 gait, flight and fleet rounds are not
in the mission-screen form the indexer reads. Their receipts are listed in
the [ledger](../../platform-status.yaml). Unlisted combinations remain
untested.
