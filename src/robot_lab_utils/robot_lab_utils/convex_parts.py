"""Convex parts of a non-convex loose-body collision mesh (R5.7).

MuJoCo and PyBullet collide a dynamic mesh as its convex hull, which fills
every notch and hollow. CoACD (approximate convex decomposition; Wei et al.,
SIGGRAPH 2022; MIT) splits it into convex parts, written next to the source
world as ``<stem>-<digest>-hull<i>.obj``. Parts already there are reused,
so a checked-in world regenerates without CoACD, and every backend collides
the same parts.
"""
import hashlib
import os

# CoACD parameters for loose-body meshes: its default concavity threshold
# (5 % of the mesh's bounding diagonal) and a fixed seed, so parts regenerate.
CONVEX_THRESHOLD = 0.05
CONVEX_SEED = 0


def convex_parts(shape, asset_dir, source_dir=None):
    """Paths of convex part OBJs (scaled, mesh frame) for a non-convex mesh shape, or None if convex.

    Parts already beside the source world (checked in) are reused, so ``--check`` needs no CoACD.
    *asset_dir* is created when new parts are written to it.
    """
    path = shape["mesh"]
    if os.path.splitext(path)[1].lower() not in (".obj", ".stl"):
        return None                                # Collada etc. keep MuJoCo's hull
    scale = [float(value) for value in shape["scale"]]
    with open(path, "rb") as stream:
        content = hashlib.sha256(stream.read()).hexdigest()
    key = "%s|%s|%s|%s|coacd-1.0.14" % (content, scale, CONVEX_THRESHOLD, CONVEX_SEED)
    stem = os.path.splitext(os.path.basename(path))[0]
    stem = "".join(c if c.isalnum() or c in "_-" else "_" for c in stem) or "mesh"
    prefix = "%s-%s-hull" % (stem, hashlib.sha1(key.encode("utf-8")).hexdigest()[:8])
    for directory in dict.fromkeys(d for d in (source_dir, asset_dir) if d and os.path.isdir(d)):
        existing = [f for f in os.listdir(directory) if f.startswith(prefix) and f.endswith(".obj")]
        if existing:
            existing.sort(key=lambda f: int(f[len(prefix):-4]))
            return [os.path.join(directory, f) for f in existing]
    import numpy as np
    import trimesh

    mesh = trimesh.load(path, force="mesh", process=False)
    mesh.apply_scale(scale)
    if mesh.is_convex:
        return None
    import coacd

    coacd.set_log_level("error")
    parts = coacd.run_coacd(coacd.Mesh(np.asarray(mesh.vertices, dtype=float), np.asarray(mesh.faces)),
                            threshold=CONVEX_THRESHOLD, seed=CONVEX_SEED, max_convex_hull=-1)
    os.makedirs(asset_dir, exist_ok=True)
    paths = []
    for index, (vertices, faces) in enumerate(parts):
        target = os.path.join(asset_dir, "%s%d.obj" % (prefix, index))
        with open(target, "w") as handle:
            handle.write("# Convex part %d of %s (CoACD, threshold %g, seed %d), metres.\n"
                         % (index, os.path.basename(path), CONVEX_THRESHOLD, CONVEX_SEED))
            handle.writelines("v %.6f %.6f %.6f\n" % tuple(v) for v in vertices)
            handle.writelines("f %d %d %d\n" % tuple(int(i) + 1 for i in f) for f in faces)
        paths.append(target)
    return paths


