# R9.3: support matrix with the December 7 seed rounds

**Update (car seeds).** `scripts/r9_3_index_missions.py
docs/status/evidence/v3-car-seeds-2026-12-07/mission-batch.yaml` added 36
car reports, so the index now holds 856 records. The regenerated matrix has
**366 measured cells**. The 12 new cells are the three cars on
`nav_warehouse` on four backends, 11 passing; MuJoCo rear-steer failed with
a recorded cause ([round](../v3-car-seeds-2026-12-07/README.md)). The
`nav_obstacle` seeds re-measure existing cells. **Update (legged navigation).** The V4 navigation check added 18 legged
reports (A1, Go2 and B2 with the yaw-rate trim, seeds 1–3), so the index
now holds 874 records. Every cell they cover was already in the matrix, so
it stays at 366 measured cells
([round](../v4-legged-motion-2026-12-07/README.md)). The text below is the
first regeneration of the day.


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
