"""Bounded 3D A* over canonical SDF collision surfaces and primitive solids.

Uses upstream trimesh proximity/containment and shared exact world/heightfield
conversion. Clearance is a declared spherical lab planning envelope. Unknown
geometry fails explicitly; this is static planning, not actor prediction.
"""
import heapq
import itertools
import math
from pathlib import Path
import time

import numpy as np


def rotation(q):
    w, x, y, z = np.asarray(q, dtype=float)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


# Heightfield clearance: exact below EXACT_WINDOW; above the surface a lower
# bound (at most CAP) from the highest vertex within the bound horizontally.
HEIGHTFIELD_CLEARANCE_CAP = 3.
HEIGHTFIELD_EXACT_WINDOW = 1.5


def _triangle_distances(p, a, ab, ac, ab_ab, ab_ac, ac_ac):
    """Distances from point ``p`` to triangles a + s ab + t ac (rows of (N, 3) arrays; the dot products
    precomputed), by Ericson's closest-point regions, highest-priority region assigned last."""
    ap = p-a
    d1, d2 = np.einsum('ij,ij->i', ab, ap), np.einsum('ij,ij->i', ac, ap)
    d3, d4, d5, d6 = d1-ab_ab, d2-ab_ac, d1-ab_ac, d2-ac_ac
    va, vb, vc = d3*d6-d5*d4, d5*d2-d1*d6, d1*d4-d3*d2
    with np.errstate(divide='ignore', invalid='ignore'):
        denominator = va+vb+vc
        s, t = vb/denominator, vc/denominator                       # interior
        u = (d4-d3)/((d4-d3)+(d5-d6))                               # edge bc
        edge = (va <= 0) & (d4-d3 >= 0) & (d5-d6 >= 0)
        s, t = np.where(edge, 1-u, s), np.where(edge, u, t)
        edge = (vb <= 0) & (d2 >= 0) & (d6 <= 0)                    # edge ac
        s, t = np.where(edge, 0., s), np.where(edge, d2/(d2-d6), t)
        corner = (d6 >= 0) & (d5 <= d6)                             # vertex c
        s, t = np.where(corner, 0., s), np.where(corner, 1., t)
        edge = (vc <= 0) & (d1 >= 0) & (d3 <= 0)                    # edge ab
        s, t = np.where(edge, d1/(d1-d3), s), np.where(edge, 0., t)
    corner = (d3 >= 0) & (d4 <= d3)                                 # vertex b
    s, t = np.where(corner, 1., s), np.where(corner, 0., t)
    corner = (d1 <= 0) & (d2 <= 0)                                  # vertex a
    s, t = np.where(corner, 0., s), np.where(corner, 0., t)
    offset = ap-ab*s[:, None]-ac*t[:, None]
    return np.sqrt(np.einsum('ij,ij->i', offset, offset))


class HeightfieldGrid:
    """Fast local clearance to one heightfield_grid surface (shape-local metres).

    The planner's clearance was a trimesh nearest-point query and a ray per
    sample, 7 ms on a 129-sample terrain, so a route over one ridge took 550 s
    against a 25 s budget (V9 terrain flight, 2026-12-07). This uses the
    grid's own layout. Well above the surface a precomputed maximum height
    within a radius gives a lower bound at once; nearer, only the triangles
    within a small window are measured, exactly.
    """

    def __init__(self, vertices):
        xs = np.unique(vertices[:, 0])
        self.columns = len(xs)
        self.rows = len(vertices)//self.columns
        self.grid = vertices.reshape(self.rows, self.columns, 3)
        self.x0, self.y0 = self.grid[0, 0, 0], self.grid[0, 0, 1]
        self.dx = self.grid[0, 1, 0]-self.x0
        self.dy = self.y0-self.grid[1, 0, 1]
        from numpy.lib.stride_tricks import sliding_window_view
        heights = self.grid[:, :, 2]
        # Each cell's two triangles, (top-left, bottom-left, bottom-right) and (top-left, bottom-right,
        # top-right), as a + s ab + t ac with their dot products, for the exact window.
        g = self.grid
        tl, tr, bl, br = g[:-1, :-1], g[:-1, 1:], g[1:, :-1], g[1:, 1:]
        self.a = np.stack([tl, tl], axis=2)
        self.ab = np.stack([bl-tl, br-tl], axis=2)
        self.ac = np.stack([br-tl, tr-tl], axis=2)
        self.ab_ab, self.ab_ac, self.ac_ac = (np.einsum('...i,...i->...', u, v)
                                              for u, v in ((self.ab, self.ab), (self.ab, self.ac), (self.ac, self.ac)))
        self.highest = {}
        for radius in (HEIGHTFIELD_EXACT_WINDOW, HEIGHTFIELD_CLEARANCE_CAP):
            # Every triangle reaching within ``radius`` of a point has its vertices within these spans of
            # the point's nearest vertex (r, c): the radius, a cell of triangle and half a cell of rounding.
            hr, hc = int(math.ceil(radius/self.dy))+2, int(math.ceil(radius/self.dx))+2
            padded = np.pad(heights, ((hr, hr), (hc, hc)), constant_values=-np.inf)
            self.highest[radius] = sliding_window_view(padded, (2*hr+1, 2*hc+1)).max(axis=(2, 3))

    def _cell(self, x, y):
        return (x-self.x0)/self.dx, (self.y0-y)/self.dy

    def height(self, x, y):
        """Surface height at (x, y) on the grid's triangles, or None outside the grid."""
        c, r = self._cell(x, y)
        if not (0 <= c <= self.columns-1 and 0 <= r <= self.rows-1):
            return None
        c0, r0 = min(int(c), self.columns-2), min(int(r), self.rows-2)
        fc, fr = c-c0, r-r0
        tl, tr = self.grid[r0, c0, 2], self.grid[r0, c0+1, 2]
        bl, br = self.grid[r0+1, c0, 2], self.grid[r0+1, c0+1, 2]
        if fr >= fc:                                   # (top-left, bottom-left, bottom-right)
            return tl+fr*(bl-tl)+fc*(br-bl)
        return tl+fc*(tr-tl)+fr*(br-tr)                # (top-left, bottom-right, top-right)

    def lower_bound(self, p, radius):
        """min(radius, height above every vertex within ``radius`` horizontally): no surface is nearer."""
        c, r = self._cell(p[0], p[1])
        if c < -radius/self.dx or r < -radius/self.dy or c > self.columns-1+radius/self.dx \
                or r > self.rows-1+radius/self.dy:
            return radius
        ci = min(max(int(round(c)), 0), self.columns-1)
        ri = min(max(int(round(r)), 0), self.rows-1)
        return min(radius, float(p[2]-self.highest[radius][ri, ci]))

    def clearance(self, p):
        """Signed distance to the surface (negative below it): exact below the exact window, else a lower
        bound of at least that window and at most the cap."""
        bound = max(self.lower_bound(p, HEIGHTFIELD_EXACT_WINDOW), self.lower_bound(p, HEIGHTFIELD_CLEARANCE_CAP))
        if bound >= HEIGHTFIELD_EXACT_WINDOW:
            return bound
        cap = HEIGHTFIELD_EXACT_WINDOW
        c, r = self._cell(p[0], p[1])
        span_c, span_r = cap/self.dx, cap/self.dy
        c_lo, c_hi = max(int(math.floor(c-span_c)), 0), min(int(math.ceil(c+span_c)), self.columns-1)
        r_lo, r_hi = max(int(math.floor(r-span_r)), 0), min(int(math.ceil(r+span_r)), self.rows-1)
        if c_lo >= c_hi or r_lo >= r_hi:
            return max(cap, bound)                     # no grid cell within the window horizontally
        window = (slice(r_lo, r_hi), slice(c_lo, c_hi))
        distance = float(_triangle_distances(
            np.asarray(p, dtype=float), *(array[window].reshape(-1, 3) for array in (self.a, self.ab, self.ac)),
            *(array[window].ravel() for array in (self.ab_ab, self.ab_ac, self.ac_ac))).min())
        surface = self.height(p[0], p[1])
        # Heightfields are solid below their authored surface.
        if surface is not None and p[2] < surface:
            return -min(distance, cap)
        return distance if distance <= cap else max(cap, bound)


class StaticScene:
    def __init__(self, world):
        import trimesh
        from ament_index_python.packages import get_package_share_directory
        from robot_lab_utils.mesh_assets import load_indexed_mesh
        from robot_lab_utils.sdf_world import extract_static_shapes, uri_resolver
        self.resource_stamps = {}
        def remember(path):
            path = Path(path).resolve()
            if path.is_file():
                self.resource_stamps[str(path)] = (path.stat().st_mtime_ns, path.stat().st_size)
        remember(world)
        # The shared model set, as the PyBullet and Isaac world loaders search
        # it: small_house's AWS RoboMaker furniture lives there (V5, 11-22).
        model_dirs = []
        try:
            model_dirs.append(str(Path(get_package_share_directory('robot_lab_models'))/'models'))
        except Exception:
            pass
        resolve_upstream = uri_resolver(model_dirs, package_share=get_package_share_directory)
        def resolve(uri, base_dir):
            path = resolve_upstream(uri, base_dir)
            if path:
                remember(path)
                if Path(path).is_dir():
                    for dependency in [*Path(path).glob('*.sdf'), Path(path)/'model.config']:
                        remember(dependency)
            return path
        shapes, skipped = extract_static_shapes(world, resolve, collision_only=True)
        # Actors move: the observed/tracked layer handles them (R5.11), not this static scene.
        self.dynamic_actors = [note for note in skipped if note.startswith("actor '") and 'scripted motion' in note]
        skipped = [note for note in skipped if note not in self.dynamic_actors]
        if skipped:
            raise ValueError('Incomplete aerial collision scene: '+'; '.join(skipped))
        self.shapes = []
        self.cache = {}
        self.resources = list(self.resource_stamps)
        for shape in shapes:
            item = dict(shape, rotation=rotation(shape['orientation']))
            if shape['type'] in ('mesh', 'heightmap'):
                if shape['type'] == 'mesh':
                    vertices, faces = load_indexed_mesh(shape['mesh'])
                    vertices = vertices*np.asarray(shape['scale'])
                    self.resources.append(shape['mesh'])
                else:
                    from robot_lab_utils.heightfield import heightfield_grid
                    vertices, faces = heightfield_grid(shape)
                    # Shared heightfield_grid retains shape-local metres;
                    # apply the canonical SDF pose in clearance(), as meshes.
                    self.resources.append(shape['heightmap'])
                    item['grid'] = HeightfieldGrid(vertices)
                item['surface'] = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
                item['solid'] = shape['type'] == 'mesh' and item['surface'].is_watertight
                item['bounds'] = item['surface'].bounds
                # Build the actual triangle index now. Missing rtree is an
                # installation error, never a no-obstacle fallback.
                _ = item['surface'].triangles_tree
            elif shape['type'] not in ('box', 'sphere', 'cylinder', 'plane'):
                raise ValueError('Unsupported aerial collider: '+shape['type'])
            self.shapes.append(item)

    def clearance(self, position):
        # A* checks all 26 edges of a lattice point from that same point.
        key = tuple(float(v) for v in position)
        cached = self.cache.get(key)
        if cached is not None:
            return cached
        if len(self.cache) > 200000:
            self.cache.clear()
        self.cache[key] = value = self._clearance(position)
        return value

    def _clearance(self, position):
        distance = math.inf
        for shape in self.shapes:
            p = (np.asarray(position)-shape['position']) @ shape['rotation']
            kind = shape['type']
            if kind == 'sphere':
                value = np.linalg.norm(p)-shape['size'][0]
            elif kind == 'box':
                q = abs(p)-np.asarray(shape['size'])/2
                value = np.linalg.norm(np.maximum(q, 0))+min(float(np.max(q)), 0.)
            elif kind == 'cylinder':
                radius, length = shape['size']
                q = np.array([np.linalg.norm(p[:2])-radius, abs(p[2])-length/2])
                value = np.linalg.norm(np.maximum(q, 0))+min(float(np.max(q)), 0.)
            elif kind == 'plane':
                q = np.maximum(abs(p[:2])-np.asarray(shape['size'])/2, 0)
                value = math.sqrt(float(q @ q)+p[2]**2)
            else:
                lower, upper = shape['bounds']
                bound = np.linalg.norm(np.maximum(np.maximum(lower-p, p-upper), 0))
                if bound >= distance:
                    continue
                if kind == 'heightmap':
                    distance = min(distance, shape['grid'].clearance(p))
                    continue
                _, distances, _ = shape['surface'].nearest.on_surface([p])
                value = float(distances[0])
                if shape['solid'] and shape['surface'].contains([p])[0]:
                    value = -value
            distance = min(distance, float(value))
        return distance

    def segment(self, start, end, radius, deadline, canceled):
        length = math.dist(start, end)
        a, b = np.asarray(start), np.asarray(end)
        travelled = 0.
        while True:
            if time.monotonic() > deadline or canceled():
                raise TimeoutError('Aerial planning deadline/cancellation')
            p = a if length == 0 else a+(b-a)*(travelled/length)
            clearance = self.clearance(p)-radius
            if clearance <= 1e-5:
                return False
            if travelled >= length or length-travelled < clearance:
                # The rest lies inside the free ball around p: distance is 1-Lipschitz.
                return True
            # Distance to a surface is 1-Lipschitz. Advance strictly less
            # than the available clearance so thin walls cannot be skipped.
            travelled = min(length, travelled+min(.25, .8*clearance))


def plan(scene, start, goal, radius=.6, resolution=.35, timeout=25., max_nodes=60000,
         canceled=lambda: False, min_altitude=-math.inf, max_altitude=math.inf):
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    if start.shape != (3,) or goal.shape != (3,) or not np.all(np.isfinite([start, goal])):
        raise ValueError('Finite 3D start and goal required')
    if radius <= 0 or resolution <= 0 or timeout <= 0:
        raise ValueError('Positive planning envelope, resolution and budget required')
    if not min_altitude <= start[2] <= max_altitude or not min_altitude <= goal[2] <= max_altitude:
        raise ValueError('Start/goal altitude is outside the configured flight envelope')
    deadline = time.monotonic()+timeout
    if scene.clearance(start) <= radius or scene.clearance(goal) <= radius:
        raise ValueError('Start or goal is inside the spherical collision-clearance envelope')
    if scene.segment(start, goal, radius, deadline, canceled):
        return [start.tolist(), goal.tolist()], dict(expanded=0, method='direct checked segment', radius_m=radius)
    origin = start
    lower = np.minimum(start, goal)-[6., 6., 2.]
    upper = np.maximum(start, goal)+[6., 6., 3.]
    lower[2], upper[2] = max(lower[2], min_altitude), min(upper[2], max_altitude)
    moves = [np.array(v, dtype=int) for v in itertools.product((-1, 0, 1), repeat=3) if any(v)]
    first = (0, 0, 0)
    costs, parents, counter = {first: 0.}, {}, itertools.count()
    heap = [(math.dist(start, goal), next(counter), 0., first)]
    expanded = 0
    while heap:
        if time.monotonic() > deadline or canceled():
            raise TimeoutError('Aerial A* budget/cancellation')
        _, _, cost, cell = heapq.heappop(heap)
        if cost != costs[cell]:
            continue
        expanded += 1
        if expanded > max_nodes:
            raise TimeoutError('Aerial A* node budget exceeded')
        point = origin+resolution*np.array(cell)
        if math.dist(point, goal) <= 2*resolution and scene.segment(point, goal, radius, deadline, canceled):
            cells = [cell]
            while cell in parents:
                cell = parents[cell]
                cells.append(cell)
            route = [(origin+resolution*np.array(item)).tolist() for item in reversed(cells)]+[goal.tolist()]
            # Preserve checked edges; later shortcut segments use the same
            # continuous clearance test, rather than unchecked smoothing.
            simplified, index = [route[0]], 0
            try:
                while index < len(route)-1:
                    next_index = index+1
                    for candidate in range(len(route)-1, index, -1):
                        if scene.segment(route[index], route[candidate], radius, deadline, canceled):
                            next_index = candidate
                            break
                    simplified.append(route[next_index])
                    index = next_index
            except TimeoutError:
                if canceled():
                    raise
                # Every original A* edge was already checked. Shortcutting
                # is optional and must not discard a valid bounded result.
                simplified = route
            return simplified, dict(expanded=expanded, method='bounded 26-neighbor 3D A*',
                radius_m=radius, resolution_m=resolution, geometry_scope='static exact SDF surfaces; no actor prediction')
        for move in moves:
            neighbor = tuple(np.array(cell)+move)
            candidate = origin+resolution*np.array(neighbor)
            if np.any(candidate < lower) or np.any(candidate > upper):
                continue
            candidate_cost = cost+resolution*float(np.linalg.norm(move))
            if candidate_cost >= costs.get(neighbor, math.inf):
                continue
            if not scene.segment(point, candidate, radius, deadline, canceled):
                continue
            costs[neighbor], parents[neighbor] = candidate_cost, cell
            heapq.heappush(heap, (candidate_cost+math.dist(candidate, goal), next(counter), candidate_cost, neighbor))
    raise ValueError('No collision-free route within the bounded local 3D search volume')
