"""Static world geometry from Gazebo SDF worlds, for the other backends.

Gazebo reads its ``.world`` files natively; every other backend has to be
told what is in them.  Each backend used to carry its own partial SDF reader
and each had the same gaps - primitives ignored, ``model://`` includes left
unresolved, model/link poses dropped - so a box-built arena showed up empty.
This module is the one pure-Python reader: it walks world -> model -> link ->
collision/visual -> geometry, composes the full pose chain, resolves
includes, and returns backend-neutral shapes that a backend only has to
materialise.

It has no ROS or simulator dependency, so it can run on the ROS side, in a
build tool, or be handed across a process boundary as plain data.

Shape records::

    {"type": "box" | "sphere" | "cylinder" | "plane" | "mesh" | "heightmap",
     "model": <top-level model name>,
     "position": [x, y, z],
     "orientation": [w, x, y, z],
     "size": box [sx, sy, sz] full extents | sphere [r] |
             cylinder [r, length] | plane [sx, sy] full extents,
     "mesh": <absolute path>, "scale": [sx, sy, sz]}      # meshes only
    {"type": "heightmap", "heightmap": <absolute image path>,
     "size": [sx, sy, sz]}                              # heightmaps only

Heightmap geometry is parsed but not rasterised here; see
``robot_lab_utils.heightfield`` for the image -> metre conversion.  The
``size`` is the SDF ``<size>`` in world units and the record keeps the
collision pose, which is what places the terrain in the world.
"""
import math
import os
import xml.etree.ElementTree as ET

_IDENTITY = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
_MAX_INCLUDE_DEPTH = 8


def _tag(element):
    return element.tag.rsplit("}", 1)[-1]


def _child(element, name):
    if element is None:
        return None
    for child in element:
        if _tag(child) == name:
            return child
    return None


def _children(element, name):
    if element is None:
        return []
    return [child for child in element if _tag(child) == name]


def _text(element, name, default=""):
    """Leaf text, compared to None: a childless element is falsy."""
    child = _child(element, name)
    if child is None or child.text is None:
        return default
    return child.text


def _floats(text, count, default):
    values = [float(v) for v in (text or "").split()]
    return (values + [default] * count)[:count]


def quaternion_from_rpy(roll, pitch, yaw):
    """(w, x, y, z) for SDF roll/pitch/yaw (extrinsic X-Y-Z)."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def _rotate(vector, quaternion):
    w, x, y, z = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def _multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def compose(parent, child):
    """Compose two (position, quaternion) frames."""
    rotated = _rotate(child[0], parent[1])
    return (tuple(p + r for p, r in zip(parent[0], rotated)),
            _multiply(parent[1], child[1]))


def frame_of(element):
    """(position, quaternion) of an element's <pose>, identity when absent."""
    pose = _child(element, "pose")
    if pose is None:
        return _IDENTITY
    x, y, z, roll, pitch, yaw = _floats(pose.text, 6, 0.0)
    return ((x, y, z), quaternion_from_rpy(roll, pitch, yaw))


def fuel_cache_path(uri, cache_root=None):
    """Gazebo's local copy of a Fuel model (or a file inside it), or "" if not cached.

    https://fuel.<host>/1.0/<owner>/models/<name>[/<version>][/files/<path>]
    lives at <cache>/<host>/<owner>/models/<name>/<version>/<path>, lower-cased
    owner and name, as gz-fuel-tools stores it. Nothing is downloaded here.
    """
    from urllib.parse import unquote, urlparse
    parsed = urlparse(uri)
    parts = [unquote(p) for p in parsed.path.split("/") if p]
    if parts and parts[0] == "1.0":
        parts = parts[1:]
    if len(parts) < 3 or parts[1].lower() != "models":
        return ""
    owner, name, rest = parts[0].lower(), parts[2].lower(), parts[3:]
    version = rest.pop(0) if rest and rest[0].isdigit() else None
    if rest and rest[0] == "files":
        rest = rest[1:]
    root = cache_root or os.path.join(os.path.expanduser("~"), ".ignition", "fuel")
    for host in dict.fromkeys((parsed.netloc, "fuel.gazebosim.org", "fuel.ignitionrobotics.org")):
        directory = os.path.join(root, host, owner, "models", name)
        if not os.path.isdir(directory):
            continue
        versions = sorted((v for v in os.listdir(directory) if v.isdigit()), key=int)
        chosen = version if version in versions else (versions[-1] if versions else None)
        if chosen:
            candidate = os.path.join(directory, chosen, *rest)
            if os.path.exists(candidate):
                return candidate
    return ""


def uri_resolver(model_dirs=(), package_share=None):
    """Build a resolver for model://, package://, file:// and relative URIs.

    *model_dirs* are searched for ``model://`` names; *package_share* maps a
    package name to its share directory (``get_package_share_directory`` on
    the ROS side, a source-tree lookup in tools).
    """
    def resolve(uri, base_dir):
        uri = (uri or "").strip()
        if not uri:
            return ""
        if uri.startswith(("https://fuel.", "http://fuel.")):
            return fuel_cache_path(uri)
        if uri.startswith("model://"):
            rest = uri[len("model://"):]
            for directory in model_dirs:
                candidate = os.path.join(directory, rest)
                if os.path.exists(candidate):
                    return candidate
            return ""
        if uri.startswith("package://"):
            if package_share is None:
                return ""
            package, _, rest = uri[len("package://"):].partition("/")
            try:
                candidate = os.path.join(package_share(package), rest)
            except Exception:
                return ""
            return candidate if os.path.exists(candidate) else ""
        if uri.startswith("file://"):
            # file URIs are percent-encoded (Fuel model names carry spaces).
            from urllib.parse import unquote
            uri = unquote(uri[len("file://"):])
        if os.path.isabs(uri):
            return uri if os.path.exists(uri) else ""
        candidate = os.path.normpath(os.path.join(base_dir, uri))
        if os.path.exists(candidate):
            return candidate
        # Like Gazebo's resource-path search: a relative file such as
        # ``models/<name>/meshes/x.dae`` (AWS RoboMaker models) is also found
        # under the root that holds a model directory (R6.5, 2026-11-20).
        for directory in model_dirs:
            candidate = os.path.normpath(os.path.join(os.path.dirname(os.path.normpath(directory)), uri))
            if os.path.exists(candidate):
                return candidate
        return ""
    return resolve


def _shape(geometry, frame, base_dir, resolve, model_name, skipped):
    position, orientation = frame
    record = {"model": model_name, "position": list(position),
              "orientation": list(orientation)}
    box = _child(geometry, "box")
    if box is not None:
        return dict(record, type="box", size=_floats(_text(box, "size"), 3, 1.0))
    sphere = _child(geometry, "sphere")
    if sphere is not None:
        return dict(record, type="sphere",
                    size=_floats(_text(sphere, "radius"), 1, 0.5))
    cylinder = _child(geometry, "cylinder")
    if cylinder is not None:
        return dict(record, type="cylinder",
                    size=[_floats(_text(cylinder, "radius"), 1, 0.5)[0],
                          _floats(_text(cylinder, "length"), 1, 1.0)[0]])
    plane = _child(geometry, "plane")
    if plane is not None:
        x, y, z = _floats(_text(plane, "normal", "0 0 1"), 3, 0.0)
        horizontal = math.hypot(x, y)
        if horizontal > 1e-12:
            # The local x axis lies along the surface horizontally. The
            # normal is local +z and the height follows local y.
            normal_rotation = quaternion_from_rpy(math.atan2(horizontal, z), 0.0,
                                                   math.atan2(y, x) + math.pi / 2.0)
            record["orientation"] = list(_multiply(orientation, normal_rotation))
        elif z < 0.0:
            record["orientation"] = list(_multiply(orientation, (0., 1., 0., 0.)))
        return dict(record, type="plane", size=_floats(_text(plane, "size"), 2, 100.0))
    mesh = _child(geometry, "mesh")
    if mesh is not None:
        uri = _text(mesh, "uri")
        path = resolve(uri, base_dir)
        if not path:
            skipped.append("unresolved mesh %s" % uri.strip())
            return None
        return dict(record, type="mesh", mesh=path,
                    scale=_floats(_text(mesh, "scale"), 3, 1.0))
    heightmap = _child(geometry, "heightmap")
    if heightmap is not None:
        uri = _text(heightmap, "uri")
        path = resolve(uri, base_dir)
        if not path:
            skipped.append("unresolved heightmap %s" % uri.strip())
            return None
        # SDF <size> is the terrain extent in world units.  Its third
        # component is the elevation range, not a thickness, so it is kept
        # verbatim; heightfield.py does the image -> metre conversion.
        size = _floats(_text(heightmap, "size"), 3, 1.0)
        if any(value <= 0.0 for value in size):
            skipped.append("non-positive heightmap <size> for %s" % uri.strip())
            return None
        return dict(record, type="heightmap", heightmap=path, size=size)
    polylines = _children(geometry, "polyline")
    if polylines:
        # Convex triangle prisms as ordinary STL mesh records (sdf_polyline).
        from .sdf_polyline import polyline_prisms
        try:
            outlines = [[_floats(point.text, 2, 0.0) for point in _children(line, "point")]
                        for line in polylines]
            height = max(_floats(_text(line, "height"), 1, 1.0)[0] for line in polylines)
            paths = polyline_prisms(outlines, height)
        except (ValueError, OSError) as exc:
            skipped.append("polyline in %s: %s" % (model_name, exc))
            return None
        return [dict(record, type="mesh", mesh=path, scale=[1.0, 1.0, 1.0], polyline=True) for path in paths]
    return None


def _walk_model(model, frame, base_dir, resolve, shapes, skipped,
                model_name, depth=0, collision_only=False, prefer_visual=False):
    if depth > _MAX_INCLUDE_DEPTH:
        skipped.append("include nesting too deep")
        return
    frame = compose(frame, frame_of(model))

    include = _child(model, "include")
    if include is not None:
        uri = _text(include, "uri")
        directory = resolve(uri, base_dir)
        sdf_path = os.path.join(directory, "model.sdf") if directory else ""
        if not sdf_path or not os.path.isfile(sdf_path):
            skipped.append("unresolved include %s" % uri.strip())
        else:
            try:
                root = ET.parse(sdf_path).getroot()
            except ET.ParseError as exc:
                skipped.append("unparseable %s: %s" % (sdf_path, exc))
            else:
                include_frame = compose(frame, frame_of(include))
                for nested in _children(root, "model"):
                    _walk_model(nested, include_frame,
                                os.path.dirname(sdf_path), resolve, shapes,
                                skipped, model_name, depth + 1, collision_only, prefer_visual)

    for link in _children(model, "link"):
        link_frame = compose(frame, frame_of(link))
        # Collision geometry is what physics sees; visual keeps decorative
        # models visible when they declare no collision.
        sources = _children(link, "visual") if prefer_visual else _children(link, "collision")
        if prefer_visual and not sources:
            sources = _children(link, "collision")
        if not sources and not collision_only:
            sources = _children(link, "visual")
        for source in sources:
            geometry = _child(source, "geometry")
            if geometry is None:
                continue
            result = _shape(geometry, compose(link_frame, frame_of(source)),
                            base_dir, resolve, model_name, skipped)
            for shape in (result if isinstance(result, list) else [result]):
                if shape is None:
                    continue
                # Which SDF element the shape came from (visual/collision).
                shape["element"] = _tag(source)
                if _tag(source) == "collision":
                    # Declared surface friction (ODE mu), for importers that
                    # build their own static bodies (PyBullet).
                    ode = _child(_child(_child(source, "surface"), "friction"), "ode")
                    if _text(ode, "mu"):
                        shape["mu"] = _floats(_text(ode, "mu"), 1, 0.0)[0]
                if prefer_visual:
                    material = _child(source, 'material')
                    diffuse = _text(material, 'diffuse') or _text(material, 'ambient')
                    if diffuse:
                        shape['rgba'] = _floats(diffuse, 4, 1.0)
                if shape["type"] == "plane" and _tag(source) == "visual":
                    pbr = _child(_child(source, "material"), "pbr")
                    albedo = _text(_child(pbr, "metal"), "albedo_map")
                    if albedo:
                        texture = resolve(albedo, base_dir)
                        if texture:
                            shape["albedo_map"] = texture
                        else:
                            skipped.append("unresolved plane texture " + albedo.strip())
                shapes.append(shape)

    for nested in _children(model, "model"):
        _walk_model(nested, frame, base_dir, resolve, shapes, skipped,
                    model_name, depth + 1, collision_only, prefer_visual)


def _principal_inertia(inertia, frame):
    """(principal moments, orientation) of an SDF <inertia> given in `frame`; (None, identity) if unusable.

    A tensor that is already diagonal in the model axes keeps its order.
    """
    ixx, iyy, izz = moments = [_floats(_text(inertia, key), 1, 0.0)[0] for key in ("ixx", "iyy", "izz")]
    ixy, ixz, iyz = products = [_floats(_text(inertia, key), 1, 0.0)[0] for key in ("ixy", "ixz", "iyz")]
    if not all(math.isfinite(v) for v in moments + products) or min(moments) <= 0.0:
        return None, _IDENTITY[1]
    if not any(products):
        return moments, frame[1]
    import numpy as np
    values, axes = np.linalg.eigh([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    if values[0] <= 0.0:
        return None, _IDENTITY[1]
    if np.linalg.det(axes) < 0.0:
        axes[:, 2] *= -1.0
    # The largest of the four quaternion components keeps the conversion well conditioned.
    trace = [1 + axes[0, 0] + axes[1, 1] + axes[2, 2], 1 + axes[0, 0] - axes[1, 1] - axes[2, 2],
             1 - axes[0, 0] + axes[1, 1] - axes[2, 2], 1 - axes[0, 0] - axes[1, 1] + axes[2, 2]]
    k = int(np.argmax(trace))
    a, b, c = axes[2, 1] - axes[1, 2], axes[0, 2] - axes[2, 0], axes[1, 0] - axes[0, 1]
    d, e, f = axes[0, 1] + axes[1, 0], axes[0, 2] + axes[2, 0], axes[1, 2] + axes[2, 1]
    row = [(trace[0], a, b, c), (a, trace[1], d, e), (b, d, trace[2], f), (c, e, f, trace[3])][k]
    quaternion = tuple(float(v) / (2.0 * math.sqrt(trace[k])) for v in row)
    return [float(v) for v in values], _multiply(frame[1], quaternion)


def _dynamic_body(model, base_dir='', resolve_mesh=None):
    """A loose single-link body with positive mass and supported colliders."""
    if _text(model, "static").strip().lower() not in ("false", "0"):
        return None
    links = _children(model, "link")
    if len(links) != 1 or _child(model, "include") is not None or _children(model, "model"):
        return None
    link = links[0]
    inertial = _child(link, "inertial")
    collisions = _children(link, "collision")
    mass = _floats(_text(inertial, "mass"), 1, 0.0)[0] if inertial is not None else 0.0
    if not math.isfinite(mass) or mass <= 0.0 or not collisions:
        return None
    name = model.get("name", "model")
    link_frame = frame_of(link)
    shapes = []
    supported = ('box', 'sphere', 'cylinder', 'mesh') if resolve_mesh else ('box', 'sphere', 'cylinder')
    for collision in collisions:
        geometry = _child(collision, "geometry")
        if geometry is None:
            return None
        shape = _shape(geometry, compose(link_frame, frame_of(collision)),
                       base_dir, resolve_mesh or (lambda uri, base: ""), name, [])
        if not isinstance(shape, dict) or shape['type'] not in supported:
            return None
        dimensions = shape['scale'] if shape['type'] == 'mesh' else shape['size']
        if not all(math.isfinite(v) and v > 0.0 for v in dimensions):
            return None
        if len(collisions) > 1:
            shape['collision_name'] = collision.get('name', '')
        friction = _child(_child(collision, "surface"), "friction")
        ode = _child(friction, "ode")
        if _text(ode, "mu"):
            mu = _floats(_text(ode, "mu"), 1, 0.0)[0]
            if math.isfinite(mu) and mu >= 0.0:
                shape["mu"] = mu
        rolling = _floats(_text(_child(friction, "bullet"), "rolling_friction"), 1, 0.0)[0]
        if math.isfinite(rolling) and rolling > 0.0:
            shape["rolling_friction"] = rolling
        shapes.append(shape)
    inertia = _child(inertial, "inertia")
    inertial_frame = compose(link_frame, frame_of(inertial))
    diagonal, principal = _principal_inertia(inertia, inertial_frame)
    # Without a usable inertia the importers derive the centre of mass from the colliders too.
    com = list(inertial_frame[0]) if diagonal else [0.0, 0.0, 0.0]
    # Do not infer the mass distribution of an unreviewed mesh hull.
    if any(shape['type'] == 'mesh' for shape in shapes):
        frames = (model, link, inertial, *collisions)
        if diagonal is None or any(_child(frame, 'pose') is not None and _child(frame, 'pose').get('relative_to')
                                   for frame in frames):
            return None
    position, orientation = frame_of(model)
    return dict(name=name, position=list(position), orientation=list(orientation), shapes=shapes,
                shape=shapes[0] if len(shapes) == 1 else None, mass=mass, inertia=diagonal,
                com=com, inertia_orientation=list(principal),
                mu=min((shape["mu"] for shape in shapes if "mu" in shape), default=None))


def extract_dynamic_bodies(world_path, *, resolve_mesh=None):
    """Loose objects of a world (see _dynamic_body), in model order.

    Each has a model pose, a mass, and a list of collision shapes in the
    model frame. `shape` aliases the sole collider for single primitives.
    Each collider can carry `mu`, and `rolling_friction` (m, SDF's Bullet
    element) when the world declares a rolling resistance. The common `mu` is the lowest declared
    coefficient, for backends with one material per body. `inertia` holds
    the principal moments when available, about `com` (m) and along the axes
    `inertia_orientation` (w, x, y, z), both in the model frame. Importers building free bodies call
    extract_static_shapes(..., exclude_dynamic=True) for everything else.
    Pass the world URI resolver to accept mesh parts with explicit inertia.
    """
    root = ET.parse(world_path).getroot()
    world = _child(root, "world")
    if world is None:
        world = root
    base_dir = os.path.dirname(os.path.abspath(world_path))
    return [body for body in (_dynamic_body(model, base_dir, resolve_mesh)
                              for model in _children(world, "model")) if body]


def extract_static_shapes(world_path, resolve, collision_only=False, prefer_visual=False, exclude_dynamic=False,
                          *, exclude_dynamic_meshes=False):
    """Return (shapes, skipped_notes) for every static shape in a world.

    ``exclude_dynamic`` leaves out the loose objects extract_dynamic_bodies
    returns (an importer that builds them as free bodies); by default every
    model is flattened to static geometry, as before.
    Set ``exclude_dynamic_meshes`` when the same resolver is passed to the
    free-body importer.

    Scripted ``<actor>`` elements are not static geometry and are reported in
    *skipped_notes* rather than dropped silently.
    ``prefer_visual`` is for static catalog inspection. Physics callers keep
    the existing collision-first behavior. It cannot be combined with
    ``collision_only``.
    """
    if prefer_visual and collision_only:
        raise ValueError('Visual inspection and collision-only extraction are mutually exclusive')
    root = ET.parse(world_path).getroot()
    world = _child(root, "world")
    if world is None:
        world = root
    base_dir = os.path.dirname(os.path.abspath(world_path))
    shapes, skipped = [], []
    for model in _children(world, "model"):
        if exclude_dynamic and _dynamic_body(model, base_dir, resolve if exclude_dynamic_meshes else None) is not None:
            continue
        _walk_model(model, _IDENTITY, base_dir, resolve, shapes, skipped,
                    model.get("name", "model"), collision_only=collision_only, prefer_visual=prefer_visual)
    for include in _children(world, "include"):
        wrapper = ET.Element("model")
        wrapper.append(include)
        _walk_model(wrapper, _IDENTITY, base_dir, resolve, shapes, skipped,
                    _text(include, "name") or "include", collision_only=collision_only, prefer_visual=prefer_visual)
    for actor in _children(world, "actor"):
        skipped.append("actor '%s' (scripted motion, not static geometry)"
                       % actor.get("name", "?"))
    return shapes, skipped
