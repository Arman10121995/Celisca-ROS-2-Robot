"""Keep open rooms open: static triangle surfaces instead of convex hulls.

MuJoCo's rigid flexes support non-convex triangle collision (MuJoCo >= 3).
Only direct world geoms from our flattened SDF converter are rewritten.
The original mesh remains visible (moved to geom group 2); range sensors
cast against exact copies of its triangles split into compact pieces
(group 3, see add_ray_proxies), because mj_ray tests every triangle of a
mesh it reaches and one large world mesh cost ~0.18 ms per ray.
"""
import xml.etree.ElementTree as ET
import numpy as np

from robot_lab_utils.native_control_kinematics import WORLD_MESH_BIT


# Triangles per flex.  MuJoCo's flex compile time grows much faster than
# linearly with its size: one 92k-triangle Celisca floor took 134 s to
# compile as a single triangle soup; welded and split into ~30 spatial
# pieces it takes 0.5 s.  Without the midphase (configure_world_midphase)
# a contact tests every element of the flex it touches, so pieces stay
# small: on celisca_floor_1, 1000-triangle pieces step in 1.90 ms against
# 2.04 ms for 3000 (narrowphase 0.05 vs 0.24 ms).
_FLEX_FACES = 1000


def _spatial_chunks(vertices, faces, size=_FLEX_FACES):
    """Split a mesh into compact pieces of about *size* triangles each.

    Faces are ordered along a grid of their centroids so every piece covers
    one region of the building, which keeps each flex's bounding volume
    small for collision.
    """
    if len(faces) <= size:
        return [(vertices, faces)]
    centroids = vertices[faces].mean(axis=1)
    lo, hi = centroids.min(axis=0), centroids.max(axis=0)
    cells = max(1, int(np.ceil(np.sqrt(len(faces) / size))))
    grid = np.floor((centroids[:, :2] - lo[:2]) / np.maximum(hi[:2] - lo[:2], 1e-9)
                    * (cells - 1e-9)).astype(np.int64)
    order = np.lexsort((centroids[:, 2], grid[:, 1], grid[:, 0]))
    pieces = []
    for chunk in np.array_split(faces[order], int(np.ceil(len(faces) / size))):
        used, inverse = np.unique(chunk.ravel(), return_inverse=True)
        pieces.append((vertices[used], inverse.reshape(-1, 3)))
    return pieces


def add_static_mesh_collisions(root):
    import mujoco
    from robot_lab_utils.mesh_assets import load_indexed_mesh

    assets = {mesh.get('name'): mesh for mesh in root.findall('./asset/mesh')}
    # Rigid flex/static-geom contacts have no movable DOFs. Exclude
    # world-versus-world constraints while retaining robot/world contact.
    for static in root.findall('./worldbody/geom'):
        static.set('conaffinity', '0')
    count = 0
    for geom in root.findall('./worldbody/geom'):
        if geom.get('type') != 'mesh' or (geom.get('contype') == '0' and geom.get('conaffinity') == '0'):
            continue
        asset = assets[geom.get('mesh')]
        # Fixed SDF surfaces need no solid-body mass inference. Hospital
        # portals/floors can be open planar meshes; MuJoCo's default volume
        # inference rejects them even after their contacts become rigid flexes.
        # Shell inference preserves the source vertices and robot inertias.
        asset.set('inertia', 'shell')
        # Shared vertices (STL is a triangle soup): a welded surface is a
        # sixth of the flex vertices.  No optional packages needed.
        vertices, faces = load_indexed_mesh(asset.get('file'))
        tri = vertices[faces]
        valid = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1) > 1e-12
        faces = faces[valid]
        if not len(faces):
            raise ValueError('world collision mesh has no nondegenerate triangles: ' + asset.get('file'))
        from robot_lab_utils.planar_mesh import cached_retriangulation
        vertices, faces = cached_retriangulation(vertices, faces)
        vertices = vertices * np.fromstring(asset.get('scale', '1 1 1'), sep=' ')
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, np.fromstring(geom.get('quat', '1 0 0 0'), sep=' '))
        vertices = vertices @ rotation.reshape(3, 3).T + np.fromstring(geom.get('pos', '0 0 0'), sep=' ')
        deformable = root.find('deformable')
        if deformable is None:
            deformable = ET.SubElement(root, 'deformable')
        contact = {'contype': geom.get('contype', '1'),
                   'conaffinity': geom.get('conaffinity', '1'),
                   'selfcollide': 'none'}
        # MuJoCo 3.3.1 made internal flex contacts disabled by default;
        # 3.15 removed the XML attribute. Older engines still need the
        # explicit opt-out. Preserve rigid surface contact semantics on both.
        version = tuple(int(part) for part in mujoco.__version__.split('.')[:3])
        if version < (3, 3, 1):
            contact['internal'] = 'false'
        if geom.get('friction'):
            contact['friction'] = geom.get('friction')
        for piece, (piece_vertices, piece_faces) in enumerate(_spatial_chunks(vertices, faces)):
            flex = ET.SubElement(deformable, 'flex', name=f'world_collision_{count}_{piece}',
                                 dim='2', body='world', radius='0.001', group='3',
                                 vertex=' '.join(format(v, '.9g') for v in piece_vertices.ravel()),
                                 element=' '.join(str(i) for i in piece_faces.ravel()))
            ET.SubElement(flex, 'contact', **contact)
        geom.set('contype', '0')
        geom.set('conaffinity', '0')
        count += 1
    return count


# Geom groups of the staged world.  Rendering shows 0-2; group 3 holds the
# rigid collision flexes and the ray proxies, which range sensors include.
WORLD_VISUAL_GROUP = 2
WORLD_RAY_GROUP = 3
# Collision meshes of a model drawn from its textured visuals
# (gen_mjcf_worlds.py): not rendered, and not ranged either, because their
# triangles are in the group-3 proxies.
WORLD_HIDDEN_GROUP = 4
VISUAL_PREFIX = 'visual_'
# Ray mask for range sensors: everything except the world's visual meshes
# and hidden collision meshes (their exact triangles are in the group-3
# proxies).
RANGE_SENSOR_GEOMGROUP = (1, 1, 0, 1, 0, 1)
_RAY_PROXY_FACES = 200


def add_ray_proxies(root, size=_RAY_PROXY_FACES):
    """Exact, spatially split copies of every world mesh for range sensors.

    mj_ray bounds each geom before testing its triangles one by one, so a
    building split into ~200-triangle pieces is ray-cast several times
    faster with identical hits (measured on celisca_floor_1: 360 rays in
    18 ms instead of 65 ms, distances equal to 1e-6 m).  The proxies do not
    collide and are not drawn; the original meshes stay as the visuals.
    Returns the number of proxy geoms.
    """
    from robot_lab_utils.mesh_assets import load_indexed_mesh

    assets = {mesh.get('name'): mesh for mesh in root.findall('./asset/mesh')}
    asset_root = root.find('asset')
    worldbody = root.find('worldbody')
    count = 0
    for geom in list(worldbody.findall('geom')):
        if geom.get('type') != 'mesh' or geom.get('mesh') not in assets:
            continue
        if (geom.get('name') or '').startswith(VISUAL_PREFIX):
            continue   # textured visual parts: drawn only, never ranged
        mesh = assets[geom.get('mesh')]
        if not mesh.get('file'):
            continue
        vertices, faces = load_indexed_mesh(mesh.get('file'))
        tri = vertices[faces]
        valid = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1) > 1e-12
        faces = faces[valid]
        if not len(faces):
            continue
        vertices = vertices * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
        if geom.get('group') != str(WORLD_HIDDEN_GROUP):
            geom.set('group', str(WORLD_VISUAL_GROUP))
        for piece_vertices, piece_faces in _spatial_chunks(vertices, faces, size):
            name = 'world_ray_%d' % count
            ET.SubElement(asset_root, 'mesh', name=name, inertia='shell', maxhullvert='4',
                          vertex=' '.join(format(v, '.9g') for v in piece_vertices.ravel()),
                          face=' '.join(str(i) for i in piece_faces.ravel()))
            # mj_ray skips geoms with zero alpha; group 3 is not rendered.
            ET.SubElement(worldbody, 'geom', name=name, type='mesh', mesh=name,
                          pos=geom.get('pos', '0 0 0'), quat=geom.get('quat', '1 0 0 0'),
                          group=str(WORLD_RAY_GROUP), contype='0', conaffinity='0',
                          rgba='0.5 0.5 0.5 1')
            count += 1
    return count


# Contact bit of the world flexes once the boxes have their twins.
WORLD_FLEX_BIT = WORLD_MESH_BIT


def attach_world(spec, world, prefix=''):
    """Attach a staged *world* at the origin of *spec*, mesh contact included.

    MuJoCo's attach drops the flexes of the attached model without a warning
    (3.17.0), and with them every contact with the world's mesh floors and
    walls, so they are copied here. add_static_mesh_collisions clears the
    conaffinity of the static shapes; it is restored for native models whose
    feet collide through contype alone (Barkour, Cassie). Call add_box_twins
    before compiling: it keeps the flexes and the static shapes apart.
    Returns the number of flexes.
    """
    if world.flexes:
        for static in [*world.worldbody.geoms, *world.flexes]:
            static.conaffinity = int(static.contype)
    spec.attach(world, frame=spec.worldbody.add_frame(), prefix=prefix)
    if world.flexes and spec.flexes:
        raise ValueError('The scene already has flexes; they would be doubled')
    for source in world.flexes:
        flex = spec.add_flex()
        for name in dir(source):
            if name.startswith('_') or name in ('compiler', 'id', 'info', 'name', 'signature'):
                continue
            value = getattr(source, name)
            if not callable(value):
                setattr(flex, name, value)
        flex.name = prefix + source.name
    return len(world.flexes)


def add_box_twins(spec):
    """Let boxes touch the static world meshes through a convex twin.

    MuJoCo collides a box with a flex triangle only at the box's corners and
    edges, and only within the 1 mm thickness of the surface. Boxes of every
    size fell through mesh floors and drove through mesh walls (2027-01-02);
    convex meshes of the same size did not. Each box of a robot or object
    therefore gets a massless mesh of its shape that touches nothing but the
    world flexes. The box keeps every other contact, and stays a box for the
    code that looks for one. Returns the number of twins.
    """
    import mujoco
    flexes = list(spec.flexes)
    contype = affinity = 0
    for flex in flexes:
        contype |= int(flex.contype)
        affinity |= int(flex.conaffinity)
    if not contype | affinity:
        return 0
    touching = [geom for body in spec.bodies if body.name != 'world' for geom in body.geoms
                if int(geom.contype) & affinity or contype & int(geom.conaffinity)]
    boxes = [geom for geom in touching if geom.type == mujoco.mjtGeom.mjGEOM_BOX]
    if not boxes and not affinity:
        return 0
    for flex in flexes:
        if flex.contype or flex.conaffinity:
            flex.contype, flex.conaffinity = 0, WORLD_FLEX_BIT
    for geom in touching:
        if geom.type != mujoco.mjtGeom.mjGEOM_BOX:
            geom.contype = int(geom.contype) | WORLD_FLEX_BIT
    corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], dtype=float)
    for index, geom in enumerate(boxes):
        name = 'box_twin_%d' % index
        # A model's default mesh class may set a scale.
        spec.add_mesh(name=name, scale=[1., 1., 1.], uservert=(corners * np.asarray(geom.size)).ravel())
        twin = geom.parent.add_geom(
            name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, mass=0., density=0.,
            group=WORLD_HIDDEN_GROUP, contype=WORLD_FLEX_BIT, conaffinity=0)
        twin.pos, twin.quat = geom.pos, geom.quat
        twin.alt.type, twin.alt.axisangle, twin.alt.xyaxes = geom.alt.type, geom.alt.axisangle, geom.alt.xyaxes
        twin.alt.zaxis, twin.alt.euler = geom.alt.zaxis, geom.alt.euler
        twin.friction, twin.condim, twin.priority = geom.friction, geom.condim, geom.priority
        twin.solref, twin.solimp, twin.solmix = geom.solref, geom.solimp, geom.solmix
        twin.margin, twin.gap = geom.margin, geom.gap
    return len(boxes)


def compile_world(mjcf_text):
    """(model, box twins) of a merged scene; see add_box_twins."""
    import mujoco
    if '<flex' not in mjcf_text:
        return mujoco.MjModel.from_xml_string(mjcf_text), 0
    spec = mujoco.MjSpec.from_string(mjcf_text)
    twins = add_box_twins(spec)
    return spec.compile(), twins


# Above this many world flex elements the collision midphase costs more
# than it saves: its per-step BVH refit of static triangles dominated the
# step (hospital 194k elements: 10.6 ms -> 4.7 ms per step without it,
# Celisca floor 1 70k: 4.2 -> 2.0 ms).  Disabling it only removes an
# acceleration structure: contacts and trajectories are identical.
MIDPHASE_FLEX_ELEMENTS = 5000


class StaticFlexCulling:
    """Collide each static world flex only while a moving geom is near it (P4).

    Without the midphase, the broadphase bounds every element of every
    collidable flex each step (celisca_floor_1: 1.16 of 2.5 ms). A static
    piece farther than ``margin`` beyond every moving geom's bounding sphere
    cannot touch it before the next update, so switching its collision off
    leaves the contacts unchanged. Call ``update`` before each tick's steps
    and ``restore`` before anything moves bodies outside the step loop.
    """

    _CACHE_MIN_PAIRS = 2048
    _CACHE_TRAVEL = .20  # m; expands the preliminary distance test only

    def __init__(self, model, data, margin=0.5):
        import mujoco
        mujoco.mj_forward(model, data)       # mj_kinematics alone leaves flexvert_xpos unset
        collidable = (model.flex_contype != 0) | (model.flex_conaffinity != 0)
        flexes = []
        for flex in np.flatnonzero(collidable):
            start, count = model.flex_vertadr[flex], model.flex_vertnum[flex]
            if np.any(model.flex_vertbodyid[start:start + count] != 0):
                continue                     # only flexes fixed to the world
            points = data.flexvert_xpos[start:start + count]
            pad = model.flex_radius[flex] + model.flex_margin[flex]
            flexes.append((flex, points.min(axis=0) - pad, points.max(axis=0) + pad))
        self.flexes = np.array([f for f, _, _ in flexes], dtype=int)
        self.lo = np.array([lo for _, lo, _ in flexes]).reshape(-1, 3)
        self.hi = np.array([hi for _, _, hi in flexes]).reshape(-1, 3)
        self.contype = model.flex_contype[self.flexes].copy()
        self.conaffinity = model.flex_conaffinity[self.flexes].copy()
        moving_body = (model.body_weldid != 0) | (model.body_mocapid >= 0)
        self.geoms = np.flatnonzero(moving_body[model.geom_bodyid]
                                    & ((model.geom_contype != 0) | (model.geom_conaffinity != 0)))
        self.reach = model.geom_rbound[self.geoms] + model.geom_margin[self.geoms] + float(margin)
        self._reach_squared = self.reach ** 2
        self._expanded_reach_squared = (self.reach + self._CACHE_TRAVEL + 1e-12) ** 2
        self._cached_centers = None
        self._candidate_indices = None
        self.active = np.ones(len(self.flexes), dtype=bool)

    @staticmethod
    def _overlaps(lo, hi, centers, reach_squared):
        gap = np.maximum(0., np.maximum(lo[:, None] - centers[None], centers[None] - hi[:, None]))
        return (np.einsum('fgk,fgk->fg', gap, gap) <= reach_squared[None]).any(axis=1)

    def _near(self, centers):
        if len(self.flexes)*len(centers) >= self._CACHE_MIN_PAIRS:
            if self._cached_centers is None or np.any(
                    np.sum((centers-self._cached_centers)**2, axis=1) > self._CACHE_TRAVEL**2):
                # Every centre can move at most CACHE_TRAVEL before refreshing
                # this list. The distance to an AABB changes by at most the
                # same amount, so all true overlaps remain candidates.
                expanded = self._overlaps(self.lo, self.hi, centers, self._expanded_reach_squared)
                indices = np.flatnonzero(expanded)
                self._candidate_indices = indices if len(indices)*3 < len(self.flexes)*2 else None
                if self._candidate_indices is not None:
                    self._candidate_bounds = self.lo[indices], self.hi[indices]
                self._cached_centers = centers.copy()
            if self._candidate_indices is not None:
                near = np.zeros(len(self.flexes), dtype=bool)
                lo, hi = self._candidate_bounds
                near[self._candidate_indices] = self._overlaps(lo, hi, centers, self._reach_squared)
                return near
        return self._overlaps(self.lo, self.hi, centers, self._reach_squared)

    def update(self, model, data):
        """Enable exactly the static flexes within reach; returns how many are enabled."""
        if not len(self.flexes):
            return 0
        if not len(self.geoms):
            near = np.zeros(len(self.flexes), dtype=bool)
        else:
            centers = data.geom_xpos[self.geoms]
            if not np.all(np.isfinite(centers)):
                self.restore(model)
                return len(self.flexes)
            near = self._near(centers)
        changed = near != self.active
        if changed.any():
            index = self.flexes[changed]
            model.flex_contype[index] = np.where(near[changed], self.contype[changed], 0)
            model.flex_conaffinity[index] = np.where(near[changed], self.conaffinity[changed], 0)
            self.active = near
        return int(near.sum())

    def restore(self, model):
        model.flex_contype[self.flexes] = self.contype
        model.flex_conaffinity[self.flexes] = self.conaffinity
        self.active[:] = True
        self._cached_centers = None


def configure_world_midphase(model, mode='auto'):
    """Disable MuJoCo's midphase for large static-flex worlds ('auto').

    Returns True when the midphase was disabled.
    """
    import mujoco
    mode = str(mode or 'auto').lower()
    disable = mode == 'off' or (mode == 'auto' and int(model.nflexelem) > MIDPHASE_FLEX_ELEMENTS)
    if disable:
        model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE)
    return disable
