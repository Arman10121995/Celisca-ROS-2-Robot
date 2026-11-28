# V7: swarm flocking with a peer search and migration (November 28, 2026)

**Status: the group travels and stays together (implemented, experimental).**
The peer search below kept the group together, but it did not travel. A
migration term, added later the same day, moves it 6.2–6.4 m in 120 s while
keeping all pairs in sensing range 85–100 % of the time. See
[Migration](#migration).

**Cause.** In the ROS2swarm flocking port, a member with no peer in its
3.5 m scan range drove straight on. In open space the members therefore
lost each other and drifted apart:
- 2.5 → 7.6 m on November 18;
- 2.5 → 11.1 m on November 22
  ([round](../v7-swarm-attraction-2026-11-22/README.md)).

**Change** (`robot_lab_utils/swarm_behaviours.py`). With no peer in range,
the member turns in place for one full turn to look for the group. If it
still sees none, it drives on for 3 s and then searches again. The other
flocking zones are unchanged. A unit test covers the search; the two
existing tests that expected `forward` with no peer now expect `search`.

**Measured** (Gazebo `nav_empty`; three Bumperbots in a 2.5 m triangle;
120 s `local_flocking`; same probe and session as November 22; revision
0e6cd7bd plus this change):

| Run | Mean pair distance start → end | Median / max over the phase | All pairs within sensing range | Group centroid travel |
|---|---|---|---|---|
| 1 | 2.49 → 1.51 m | 1.93 / 2.52 m | 92 % | 0.80 m |
| 2 | 2.49 → 2.04 m | 1.70 / 2.49 m | 100 % | 0.24 m |
| 11-22 (before) | 2.49 → 11.1 m | 9.73 / 11.1 m | 24 % | 2.82 m |

- **Cohesion holds.** The members stay together, with no pair closer than
  0.47 m.
- **No collective motion.** The group's centre moved less than 1 m in 120 s:
  members spend their time turning and searching rather than moving as a
  flock. A migration term, or alignment from sensed peer motion, is still
  needed. This remains open.

**Tried and reverted: steering while moving.** Separation and cohesion
turns were given half the cruise speed forward, so that members drift
while correcting (`steer-*-reverted-result.json`):

| Run | Mean pair distance end | Median / max | Within sensing range | Centroid travel |
|---|---|---|---|---|
| steer 1 | 2.20 m | 2.07 / 2.49 m | 100 % | 0.40 m |
| steer 2 | 4.32 m | 1.99 / 4.32 m | 79 % | 3.82 m |

Only one run travelled, and that run lost cohesion. The change is
reverted; the peer search alone stays.

## Migration

**Change.** The swarm command takes `migrate: true` with its `heading`.
`LocalBehaviour` receives each member's measured world heading: the fleet
anchor plus odom yaw, from `fleet_controller._neighbor`.

- **When it steers.** Only where a member sees its peers and would drive
  straight on ('forward', and balanced cohesion). There it steers toward
  the heading at gain 1, capped at 0.3 of its turn rate.
- **What is unchanged.** Separation, avoidance, cohesion turns and the peer
  search.
- **Opt-in.** Without `migrate`, behaviour is unchanged.
- **Test.** `test_flocking_migration_steers_only_while_peers_are_seen`.
- **Probe.** `swarm_probe.py` gained the optional `CASE_SWARM_EXTRA` JSON;
  it is a no-op when unset.

**Measured** (same triangle, probe and 120 s; heading 0, +x):

| Run | Pair median / max | All pairs within sensing range | Centroid travel |
|---|---|---|---|
| peers-1 (final) | 1.36 / 3.92 m | 85 % | **6.19 m** |
| peers-2 (final) | 1.67 / 2.49 m | 100 % | **6.38 m** |
| migrate-1 (also while searching, reverted) | 3.77 / 4.64 m | 33 % | 5.47 m |
| migrate-2 (also while searching, reverted) | 2.38 / 7.05 m | 53 % | 5.41 m |
| flocking-1/2 (no migration, above) | 1.93 / 1.70 m median | 92 / 100 % | 0.80 / 0.24 m |

The first variant also steered members that had lost their peers. Those
members drove off along the heading and the group spread. Migrating only
while peers are seen keeps the search as it was.

Reproduce: `run_migration_peers.sh` (final) and `run_migration.sh` (first
variant, built before the change).

Metrics are from `flock_metrics.py` (`flock-metrics.jsonl`). Traces are on
SSD under `robot_lab_runtime/v7-swarm-flocking-20261128`. Their hashes are
in `runtime-sha256.txt`.
