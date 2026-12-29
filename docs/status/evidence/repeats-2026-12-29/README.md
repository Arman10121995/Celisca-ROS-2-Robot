# December 27–28 mission repeats reviewed December 29

The [collector](collect.py) reads the original SSD reports, checks each
successful route's steps and links each gait acquisition or navigation to
its producer result. Run it from the workspace after sourcing
`scripts/ssd_env.sh`. File digests and recorded revisions are included.
This is a scoped audit. It leaves the older release matrix intact.

| Workload | What the reports show |
|---|---|
| [Bumperbot on simple_office](office.json) | At `310fcc02`, Navigation passed 6/6 Gazebo, 3/3 MuJoCo, 3/3 Isaac and 1/1 PyBullet. This round covers cancel, resume and the second goal. |
| [Oomwoo on celisca_floor_1_furniture](vacuum.json) | At `310fcc02`, the Gazebo two-room job stopped 3/3 times at 59.4–59.5% coverage. In the first job the event stream shows repeated cliffs and bumps. The new rear clearance search needs a separate repeat. |
| [Hill Navigation](hills.json) | At `cd7b878a`, footprint clearing on vs off gave A1 3/6 vs 0/6, B2 6/12 vs 4/12, Go2 3/6 vs 3/6, G1 3/6 vs 1/6. Compare the same seed and world within each robot. Some individual combinations still fail. |
| [Multi-leg map acquisition and navigation](terrain.json) | Of 23 acquisitions, 20 succeeded. 18 of those 20 completed navigation, including three flat Gazebo hexapod repeats. The Gazebo centipede failed low and rough relief navigation. The PyBullet centipede on both maps and octopod on rough relief reported interrupted acquisition. Navigation was never attempted in those three runs. |

The gait runs used `b6d5c871` and `310fcc02` working trees. These totals count
individual cases, including repeats. They do not imply every robot and
simulator was exercised on each terrain.
