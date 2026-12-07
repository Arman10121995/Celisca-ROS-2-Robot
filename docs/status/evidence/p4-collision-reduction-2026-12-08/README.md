# P4: can the large worlds' collision surfaces get cheaper without changing them? (December 8, 2026)

**Status: measured; no change adopted.** After the November culling work,
MuJoCo spends most of a large world's step updating its static collision
flexes. These measurements test the two remaining ways to make that cheaper.
Neither keeps the collision surface, so the large worlds stay below real time
on MuJoCo 3.17.

## Step cost scales with static flex elements (`flex_step_scaling.py`)

A single static world flex (all vertices on the world body, `flex_rigid`
true) under a falling box, 500 steps of 2 ms:

| Vertices | Elements | Step |
|---|---|---|
| 2,500 | 4,802 | 0.19 ms |
| 14,400 | 28,322 | 1.19 ms |
| 40,000 | 79,202 | 3.80 ms |

**Reading.**

- The cost is about 0.047 ms per 1,000 elements.
- MuJoCo does not skip rigid world flexes in its per-step kinematics.
- Culling contacts (November) cannot remove this part.

## Flat regions as convex geoms (`planar_regions.txt`)

**Idea.** Flat regions could become thin convex geoms, which a static
world needs no per-step vertex work for.

**Measurement.** celisca_floor_1's collision surface, after the existing
coplanar retriangulation, has 41,648 vertices and 70,029 faces:

| Faces | Count |
|---|---|
| In coplanar groups | 17,715 (2,298 groups) |
| Single faces with no coplanar neighbour | 52,314 |

**Conclusion.** Converting the flat groups would remove a quarter of the
elements at most. That cannot bring the step under the 2 ms budget.

## Simplification (`simplification_error.py`, `simplification_error.txt`)

**Method.** Quadric edge-collapse simplification (`fast_simplification`) of
the same surface. The deviation is measured both ways with Open3D distance
queries on 200,000 surface samples.

| Faces removed | Faces | Max deviation, original → simplified | Max deviation, simplified → original |
|---|---|---|---|
| 30 % | 49,019 | 3.21 m | 0.026 m |
| 50 % | 35,014 | 3.22 m | 0.044 m |
| 70 % | 21,008 | 3.24 m | 0.129 m |
| 90 % | 7,001 | 3.24 m | 0.179 m |

**Conclusion.**

- Even a 30 % reduction deletes whole small parts. Some original surface
  ends up 3.2 m from anything left.
- An unbounded simplifier therefore removes furniture and fittings a robot
  can touch.
- A bounded one would keep almost all of the 52,314 curved or irregular
  faces.

## Conclusion

- P4's done-when ("RTF ≥ 1 on the large worlds, with the same contacts")
  cannot be met by reducing the collision mesh.
- What remains needs an engine-side change: MuJoCo skipping kinematics for
  rigid world flexes, or native non-convex static meshes.
- The November state stands: celisca_floor_1 0.81–0.83, hospital 0.43.

## Files

- **Benchmark.** `flex_step_scaling.py` and `.txt`.
- **Region count.** `planar_regions.txt`, the count from the staged and
  retriangulated mesh.
- **Simplification.** `simplification_error.py` and `.txt`.
