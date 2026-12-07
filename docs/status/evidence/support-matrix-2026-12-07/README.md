# R9.3: support matrix with the December 7 seed round

`scripts/r9_3_index_missions.py docs/status/evidence/v2-nav-seeds-2026-12-07/mission-batch.yaml`
added 32 records to [runtime-evidence-index.yaml](../../runtime-evidence-index.yaml),
which now holds 820 records. `scripts/r9_3_support_matrix.py --out-directory <this folder>`
then regenerated the matrix: **354 measured cells**, the same count as on November 22.

The new records are Bumperbot and Labbot on four backends and two maps with
seeds 2 and 3. All passed, and each re-measures a cell that was already in
the matrix ([round](../v2-nav-seeds-2026-12-07/README.md)).

December's other rounds are not in this matrix, because they are not in the
mission-screen form the indexer reads. Their receipts are listed in the
[ledger](../../platform-status.yaml). They are the terrain drive, walk and
flight rounds, SLAM, PyBullet flight, mesh payloads, Isaac tracks and RMF
lift. Unlisted combinations remain untested.
