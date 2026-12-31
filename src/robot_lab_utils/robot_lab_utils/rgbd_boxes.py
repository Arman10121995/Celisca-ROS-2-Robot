"""Known-size upright targets from color pixels and aligned metric depth.

No simulator object pose is an input. Appearance/size/upright assumptions are declared
configuration, not semantic recognition or a general six-DOF pose estimator.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation


def workcell_intrinsics(k, width, height, simulator):
    """Convert Fortress CameraInfo to the pixel centres of its rendered image."""
    from robot_lab_utils.camera_model import OAKD, intrinsics

    k = np.array(k, dtype=float, copy=True).reshape(3, 3)
    if simulator == 'gazebo' and tuple(k[:2, 2]) == (width / 2, height / 2):
        k[:2, 2] = intrinsics(width, height, OAKD['horizontal_fov'])[2:]
    return k


def bindings(document, *, allow_primitives=False, simulator=''):
    schema = document.get('schema') if isinstance(document, dict) else None
    primitives = allow_primitives and schema == 'robot_lab.rgbd_primitives.v1'
    if schema != 'robot_lab.rgbd_boxes.v1' and not primitives:
        raise ValueError('Choose an rgbd_boxes.v1 configuration')
    rows=document.get('objects' if primitives else 'boxes')
    if not isinstance(rows,list) or not 1<=len(rows)<=16:raise ValueError('Configure 1–16 RGB-D targets')
    result={}
    for row in rows:
        if not isinstance(row,dict):raise ValueError('Each box needs a binding')
        # A renderer can change the appearance, never the source geometry.
        appearance = row.get('appearance', {})
        if not isinstance(appearance, dict):
            raise ValueError('Expected renderer-specific appearance settings')
        override = appearance.get(simulator, {})
        if (not isinstance(override, dict) or set(override) - {'hsv_low', 'hsv_high', 'median_rgb', 'white_foot'}
                or not isinstance(override.get('median_rgb', False), bool)
                or not isinstance(override.get('white_foot', False), bool)):
            raise ValueError('Only HSV bounds, white_foot and median_rgb can vary with the renderer')
        row = {**row, **override}
        shape = row.get('shape') if primitives else 'box'
        if shape not in ('box', 'cylinder'):
            raise ValueError('Choose a box or an upright cylinder')
        name=row.get('object');size=np.asarray(row.get('size_m'),dtype=float)
        low=np.asarray(row.get('hsv_low'),dtype=float);high=np.asarray(row.get('hsv_high'),dtype=float)
        if not isinstance(name,str) or not 1<=len(name)<=200 or name in result:
            raise ValueError('Each box needs a unique named object')
        if size.shape!=(3,) or not np.all(np.isfinite(size)) or np.any(size<.01) or np.any(size>1.):
            raise ValueError('Known box dimensions must be 0.01–1 m')
        if shape == 'cylinder' and not np.isclose(size[0], size[1], rtol=0., atol=1e-6):
            raise ValueError('Use [diameter, diameter, height] for an upright cylinder')
        if (low.shape!=(3,) or high.shape!=(3,) or not np.all(np.isfinite([low,high]))
                or np.any(low<0) or np.any(high>[179,255,255]) or np.any(high<low)
                or np.any(low!=np.floor(low)) or np.any(high!=np.floor(high))):
            raise ValueError('Use ordered integer OpenCV HSV bounds')
        noise=float(row.get('depth_noise_m',.001))
        if not math.isfinite(noise) or not .0001<=noise<=.003:
            raise ValueError('Declared depth noise must be 0.1–3 mm')
        for old in result.values():
            if np.all(high>=old['hsv_low']) and np.all(np.asarray(old['hsv_high'])>=low):
                raise ValueError('Named box color ranges must not overlap')
        result[name]=dict(object=name,size_m=size.tolist(),hsv_low=low.astype(int).tolist(),
                          hsv_high=high.astype(int).tolist(),depth_noise_m=noise)
        if override.get('median_rgb'):
            result[name]['median_rgb'] = True
        if primitives:
            result[name]['shape'] = shape
            if 'foot_collision' in row:
                foot = row['foot_collision']
                if shape != 'cylinder' or not isinstance(foot, str) or not foot.strip():
                    raise ValueError('A stepped target needs a cylindrical post and named foot')
                result[name]['foot_collision'] = foot
        if override.get('white_foot'):
            if 'foot_collision' not in result[name]:
                raise ValueError('A white foot requires a stepped target')
            result[name]['white_foot'] = True
    return result


def mesh_top_outline(vertices, size):
    """Local XY boundary for a flat-topped foot with a half-turn symmetry."""
    from scipy.spatial import ConvexHull

    vertices = np.asarray(vertices, dtype=float)
    top = vertices[np.isclose(vertices[:, 2], size[2] / 2, rtol=0., atol=1e-6), :2]
    if len(top) < 4 or np.linalg.matrix_rank(top - top.mean(axis=0)) < 2:
        raise ValueError('Mesh foot needs a flat top with a measurable rim')
    hull = ConvexHull(top)
    ring = top[hull.vertices]
    # The observed rim must span the collision bounds. Do not infer the
    # pose of asymmetric feet from a rectangle observable only modulo pi.
    if (len(ring) % 2 or not np.allclose(np.roll(ring, len(ring)//2, axis=0), -ring, atol=1e-6)
            or not np.allclose(np.ptp(ring, axis=0), size[:2], atol=1e-6)
            or hull.volume < .7 * size[0] * size[1]):
        raise ValueError('Mesh foot needs a centered, half-turn symmetric upper outline')
    return ring.tolist()


def _check_mesh_outline(rim, outline, centre, yaw, pixel_bound):
    """Compare support distances along the mesh edges and corner bisectors."""
    local = (rim[:, :2] - centre) @ Rotation.from_euler('z', yaw).as_matrix()[:2, :2]
    ring = np.asarray(outline)
    edges = np.roll(ring, -1, axis=0) - ring
    normals = np.column_stack((edges[:, 1], -edges[:, 0]))
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    axes = np.vstack((normals, normals + np.roll(normals, 1, axis=0)))
    axes /= np.linalg.norm(axes, axis=1)[:, None]
    errors = (local @ axes.T).max(axis=0) - (ring @ axes.T).max(axis=0)
    # Pixel centers can fall just inside both edges of a corner. Reject
    # excess material too, e.g. a square corner on a chamfered part.
    if errors.min() < -max(.002, 1.6 * pixel_bound) or errors.max() > max(.001, .6 * pixel_bound):
        raise ValueError('Visible rim disagrees with the declared mesh outline')


def estimate_box(rgb,depth,k,distortion,world_from_camera,binding):
    if binding.get('shape', 'box') != 'box':
        raise ValueError('Expected a box binding')
    return estimate_primitive(rgb, depth, k, distortion, world_from_camera, binding)


def estimate_primitive(rgb,depth,k,distortion,world_from_camera,binding,*,held=False):
    """Pose of the declared object from its complete visible top face.

    *held*: the object hangs in a gripper and its sides may run past the image
    edge of a camera on the wrist (the Stretch 3 gripper D405 sees the top of
    a block in its jaws). Then only the top face must lie inside the image.
    """
    import cv2
    rgb=np.asarray(rgb);depth=np.asarray(depth);k=np.asarray(k,dtype=float)
    world=np.asarray(world_from_camera,dtype=float);distortion=np.asarray(distortion,dtype=float)
    if (rgb.ndim!=3 or rgb.shape[2]!=3 or rgb.dtype!=np.uint8 or depth.shape!=rgb.shape[:2]
            or not 16<=rgb.shape[0]<=960 or not 16<=rgb.shape[1]<=1280):
        raise ValueError('Bounded aligned RGB8 and metric depth images required')
    if (k.shape!=(3,3) or not np.all(np.isfinite(k)) or min(k[0,0],k[1,1])<=0
            or not np.all(np.isfinite(distortion)) or world.shape!=(4,4)
            or not np.all(np.isfinite(world)) or not np.allclose(world[3],[0,0,0,1])
            or not np.allclose(world[:3,:3].T@world[:3,:3],np.eye(3),atol=1e-6)
            or not np.isclose(np.linalg.det(world[:3,:3]),1.,atol=1e-6)):
        raise ValueError('Calibrated camera and rigid world transform required')
    if binding.get('median_rgb'):
        rgb = cv2.medianBlur(rgb, 3)
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    mask=cv2.inRange(hsv,np.asarray(binding['hsv_low'],dtype=np.uint8),np.asarray(binding['hsv_high'],dtype=np.uint8))
    coloured=mask
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),dtype=np.uint8))
    count,labels,stats,_=cv2.connectedComponentsWithStats(mask)
    candidates=[i for i in range(1,count) if stats[i,cv2.CC_STAT_AREA]>=80]
    if len(candidates)!=1:raise ValueError('Need exactly one visible object of the configured color')
    label=candidates[0]
    if binding.get('white_foot'):
        # Fortress renders the OBJ foot white. First require a unique
        # colored post, then include only adjacent bright neutral pixels.
        post = labels == label
        combined = cv2.inRange(hsv, (0, 0, 225), (179, 25, 255))
        combined[post] = 255
        _, labels, stats, _ = cv2.connectedComponentsWithStats(combined)
        label = labels[post][0]
    x,y,width,height,_=stats[label]
    if min(width,height)<12 or (not held and (x<2 or y<2 or x+width>rgb.shape[1]-2 or y+height>rgb.shape[0]-2)):
        raise ValueError('Object too small or clipped by the image boundary')
    ys,xs=np.nonzero(labels==label);values=depth[ys,xs].astype(float)
    valid=np.isfinite(values)&(values>=.08)&(values<=3.)
    if np.mean(valid)<.9:raise ValueError('Too many missing/out-of-range object depths')
    xs,ys,values=xs[valid],ys[valid],values[valid]
    stride=max(1,math.ceil(len(values)/20000));xs,ys,values=xs[::stride],ys[::stride],values[::stride]
    rays=cv2.undistortPoints(np.column_stack((xs,ys)).astype(float).reshape(-1,1,2),k,distortion).reshape(-1,2)
    camera=np.column_stack((rays,np.ones(len(rays))))*values[:,None]
    points=camera@world[:3,:3].T+world[:3,3]
    noise=binding['depth_noise_m'];band=max(.0015,3*noise)
    top_mask=np.abs(points[:,2]-np.percentile(points[:,2],95))<=band
    top=points[top_mask]
    if len(top)<50:raise ValueError('Insufficient visible top-face depth points')
    if held and (xs[top_mask].min()<2 or ys[top_mask].min()<2 or xs[top_mask].max()>rgb.shape[1]-3
                 or ys[top_mask].max()>rgb.shape[0]-3):
        raise ValueError('Top face clipped by the image boundary')
    pixel_hull=cv2.convexHull(np.column_stack((xs[top_mask],ys[top_mask])).astype(np.float32))
    if len(top)*stride<.7*cv2.contourArea(pixel_hull):raise ValueError('Top-face color coverage is incomplete')
    center=top.mean(axis=0);_,singular,vectors=np.linalg.svd(top-center,full_matrices=False)
    if singular[1]<.002 or singular[2]>.18*singular[1] or abs(vectors[-1,2])<.995:
        raise ValueError('A complete upright planar top face is required')
    known = np.asarray(binding['size_m'], dtype=float)
    hull = cv2.convexHull(top[:, :2].astype(np.float32))
    if binding.get('shape', 'box') == 'cylinder':
        centre, diameter = _fit_cylinder_lid(hull, known[0])
        observed = np.array([diameter, diameter])
        yaw, symmetry = 0., None  # rotations of a circular lid are indistinguishable
        shape, description = 'cylinder', 'Known-size upright colored cylinder'
    else:
        try:
            centre, observed, yaw, symmetry = _fit_box_top(top, hull, known)
            hidden = 0.
        except ValueError as exc:
            if not held or 'does not match' not in str(exc):
                raise
            centre, observed, yaw, symmetry, hidden = _complete_held_top(
                top, known, depth, k, distortion, world, band)
        if symmetry == 4 and not held and 'foot_collision' not in binding:
            # The opening above removes speckle but also trims the corners.
            # Give the target back its own border pixels for the heading.
            whole = (coloured > 0) & (cv2.dilate((labels == label).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
            whole &= np.isfinite(depth) & (depth >= .08) & (depth <= 3.)
            ys, xs = np.nonzero(whole)
            rays = cv2.undistortPoints(np.column_stack((xs, ys)).astype(float).reshape(-1, 1, 2), k, distortion)
            face = (np.column_stack((rays.reshape(-1, 2), np.ones(len(xs)))) * depth[ys, xs].astype(float)[:, None]
                    ) @ world[:3, :3].T + world[:3, 3]
            yaw = _square_heading(face[np.abs(face[:, 2] - np.median(top[:, 2])) <= band, :2])
        shape, description = 'box', 'Known-size upright colored box'
    position = [float(centre[0]), float(centre[1]), float(np.median(top[:, 2]) - known[2] / 2)]
    pixel_bound = float(np.max(values) / min(k[0, 0], k[1, 1]))
    reference = f'collision_{shape}_center'
    if 'foot_collision' in binding:
        # A round lid gives no heading. Use the exposed rim of the lower
        # face for yaw and require agreement with the lid.
        foot_size = np.asarray(binding['foot_size_m'])
        foot_z = position[2] - binding['post_center_z_m'] + binding['foot_top_z_m']
        rim = points[np.abs(points[:, 2] - foot_z) <= band]
        if len(rim) < 50:
            raise ValueError('Insufficient depth on the rectangular foot or mesh rim')
        foot_hull = cv2.convexHull(rim[:, :2].astype(np.float32))
        foot_centre, edges, yaw, symmetry = _fit_box_top(rim, foot_hull, foot_size)
        # Both opposing edges are measured at pixel centers. Each may be
        # just under a pixel inside the silhouette, never a pixel outside.
        if (math.dist(foot_centre, centre) > .003 or
                abs(edges[0] - edges[1]) < max(.003, pixel_bound) or
                np.any(edges > foot_size[:2] + .003) or
                np.any(edges < foot_size[:2] - max(.003, 2 * pixel_bound))):
            raise ValueError('Post and foot geometry disagree or heading is ambiguous')
        position[2] -= binding['post_center_z_m']
        shape, description = 'compound', 'Upright cylindrical post on a centered rectangular foot'
        if 'foot_outline_m' in binding:
            _check_mesh_outline(rim, binding['foot_outline_m'], foot_centre, yaw, pixel_bound)
            description = 'Upright cylindrical post on a mesh foot with a known upper outline'
        reference = 'compound_model_origin'
    bound = 3 * noise + 2 * pixel_bound + float(np.max(np.abs(observed-known[:2]))) / 2 + float(np.std(top[:, 2]))
    if not math.isfinite(bound) or bound > .02:
        raise ValueError('Declared target uncertainty exceeds 2 cm')
    return dict(object=binding['object'],type=shape,size=known.tolist(),position=position,
        orientation_wxyz=Rotation.from_euler('z',yaw).as_quat()[[3,0,1,2]].tolist(),
        pose_reference=reference,position_std_bound_m=bound,
        observed_top_size_m=observed.tolist(),top_points=len(top),yaw_symmetry_order=symmetry,
        **({'hidden_top_edge_m': round(hidden, 4)} if binding.get('shape', 'box') != 'cylinder' and hidden else {}),
        scope=description+'; declared depth/pixel bound, not calibrated covariance')


def _fit_cylinder_lid(hull, known_diameter):
    import cv2

    centre, radius = cv2.minEnclosingCircle(hull)
    diameter = 2 * radius
    expected_area = math.pi * (known_diameter / 2) ** 2
    if abs(diameter - known_diameter) > max(.003, .12 * known_diameter):
        raise ValueError('Visible lid does not match the known cylinder diameter')
    if cv2.contourArea(hull) < .80 * expected_area:
        raise ValueError('Cylinder lid is incomplete or occluded')
    return centre, diameter


def _square_heading(points):
    """Heading of a square face from its area, modulo a quarter turn.

    A rectangle around the outermost pixels snaps to the pixel grid: a 4 cm
    cube is 14 pixels wide in the overhead camera, and 12 degrees read as 0.
    The fourth moment uses every pixel. For a square it is real and negative
    along the edges, so its phase is four times the heading.
    """
    local = (points - points.mean(axis=0)) @ np.array([1., 1j])
    return float(np.angle(-np.mean(local ** 4))) / 4


def _complete_held_top(top, known, depth, k, distortion, world, band):
    """A held box whose top face a finger cuts short on one side: anchor it at the visible opposite edge.

    One side must match the known size and the other be short by at most 40 %. The missing strip is tested on
    each end in the image: on the hidden end something nearer the camera covers it (the finger), on the open end
    the depth lies beyond the face. Exactly one hidden end is required. Returns _fit_box_top's values and the
    hidden width; observed stays the measured (short) size, so the uncertainty bound keeps that half width.
    """
    import cv2

    rectangle = cv2.minAreaRect(top[:, :2].astype(np.float32))
    sides = cv2.boxPoints(rectangle).astype(float)
    axes = [sides[1]-sides[0], sides[2]-sides[1]]
    lengths = np.array([np.linalg.norm(axis) for axis in axes])
    if abs(lengths[0]-known[0])+abs(lengths[1]-known[1]) > abs(lengths[1]-known[0])+abs(lengths[0]-known[1]):
        axes, lengths = axes[::-1], lengths[::-1]
    tolerance = np.maximum(.003, known[:2]*.12)
    error = lengths - known[:2]
    short = int(np.argmin(error))
    if (abs(error[1-short]) > tolerance[1-short] or not -.4*known[short] <= error[short] < -tolerance[short]):
        raise ValueError('Visible rectangle does not match known box dimensions')
    missing = float(-error[short])
    direction = axes[short]/lengths[short]
    along = axes[1-short]/lengths[1-short]
    centre = np.asarray(rectangle[0], dtype=float)
    z = float(np.median(top[:, 2]))
    camera_from_world = np.linalg.inv(world)
    hidden_ends = []
    for sign in (1., -1.):
        offsets = [sign*(lengths[short]/2 + t*missing)*direction + a*lengths[1-short]*along
                   for t in (.25, .5, .75) for a in np.linspace(-.35, .35, 5)]
        points = np.array([[*(centre+o), z] for o in offsets])
        local = points @ camera_from_world[:3, :3].T + camera_from_world[:3, 3]
        pixels, _ = cv2.projectPoints(local, np.zeros(3), np.zeros(3), k, distortion)
        pixels = np.rint(pixels.reshape(-1, 2)).astype(int)
        inside = ((pixels[:, 0] >= 0) & (pixels[:, 0] < depth.shape[1]) & (pixels[:, 1] >= 0)
                  & (pixels[:, 1] < depth.shape[0]) & (local[:, 2] > 0))
        if not np.all(inside):
            raise ValueError('Top face clipped by the image boundary')
        seen = depth[pixels[:, 1], pixels[:, 0]].astype(float)
        nearer = np.isfinite(seen) & (seen < local[:, 2] - band)
        if np.mean(nearer) >= .8:
            hidden_ends.append(sign)
        elif np.mean(nearer) > .2:
            raise ValueError('Held top face partly covered on an ambiguous side')
    if len(hidden_ends) != 1:
        raise ValueError('Visible rectangle does not match known box dimensions')
    centre = centre + hidden_ends[0]*missing/2*direction
    square = abs(known[0]-known[1]) < 1e-6
    period = math.pi/2 if square else math.pi
    edge = axes[0]
    yaw = (math.atan2(edge[1], edge[0])+period/2) % period-period/2
    return centre, lengths, yaw, 4 if square else 2, missing


def _fit_box_top(top, hull, known):
    import cv2

    rectangle=cv2.minAreaRect(top[:,:2].astype(np.float32))
    measured=np.asarray(rectangle[1])
    if np.min(measured)<=0:raise ValueError('Degenerate top-face rectangle')
    sides=cv2.boxPoints(rectangle).astype(float)
    edge=sides[1]-sides[0];other=sides[2]-sides[1]
    observed=np.array([np.linalg.norm(edge),np.linalg.norm(other)])
    if abs(observed[0]-known[0])+abs(observed[1]-known[1])>abs(observed[1]-known[0])+abs(observed[0]-known[1]):
        edge=other;observed=observed[::-1]
    tolerance=np.maximum(.003,known[:2]*.12)
    if np.any(np.abs(observed-known[:2])>tolerance):raise ValueError('Visible rectangle does not match known box dimensions')
    if cv2.contourArea(hull)<.7*float(known[0]*known[1]):raise ValueError('Top face is incomplete or occluded')
    # A rectangle has pi yaw symmetry; a square has pi/2 symmetry. Report
    # the canonical representative instead of claiming observable face labels.
    square=abs(known[0]-known[1])<1e-6;period=math.pi/2 if square else math.pi
    yaw=(math.atan2(edge[1],edge[0])+period/2)%period-period/2
    return rectangle[0], observed, yaw, 4 if square else 2
