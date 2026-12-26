"""Ray-cast the cube on both tables from a downward camera and run the pose estimator (from the workspace root)."""
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from robot_lab_utils.camera_model import OAKD
from robot_lab_utils.rgbd_boxes import bindings, estimate_primitive

TARGETS = 'src/robot_lab_maps/maps/arm_pick_place_lab/rgbd_targets.yaml'
WIDTH, HEIGHT = 320, 240
focal = WIDTH / 2 / np.tan(OAKD['horizontal_fov'] / 2)
K = np.array([[focal, 0, WIDTH / 2], [0, focal, HEIGHT / 2], [0, 0, 1.]])
cube = bindings(yaml.safe_load(open(TARGETS)), allow_primitives=True, simulator='mujoco')['pickup_cube']
rng = np.random.default_rng(1)


def hit(origin, rays, centre, rotation, half):
    """Distance along each ray to a box, or infinity."""
    origin, rays = (origin - centre) @ rotation, rays @ rotation
    with np.errstate(divide='ignore', invalid='ignore'):
        a, b = (-half - origin) / rays, (half - origin) / rays
    near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
    return np.where((near <= far) & (near > 0), near, np.inf)


def render(camera_x, centre, yaw):
    world = np.eye(4)
    world[:3, :3] = Rotation.from_quat([2**-.5, 2**-.5, 0, 0]).as_matrix()
    world[:3, 3] = [camera_x, 0, .95]
    v, u = np.mgrid[:HEIGHT, :WIDTH]
    rays = np.stack(((u + .5 - WIDTH / 2) / focal, (v + .5 - HEIGHT / 2) / focal, np.ones(u.shape)), -1) @ world[:3, :3].T
    scene = [hit(world[:3, 3], rays, np.array([.5, y, .15]), np.eye(3), np.full(3, .15)) for y in (-.25, .25)]
    scene = np.minimum(np.minimum(*scene), -world[2, 3] / rays[..., 2])
    seen = hit(world[:3, 3], rays, centre, Rotation.from_euler('z', yaw).as_matrix(), np.full(3, .02))
    rgb = np.full((HEIGHT, WIDTH, 3), (110, 80, 50), np.uint8)
    rgb[seen < scene] = (200, 25, 20)
    return rgb, np.minimum(scene, seen) + rng.normal(0, .001, u.shape), world


for camera_x in (.50, .64):
    for table_y in (-.25, .25):
        errors, headings, refused = [], [], []
        for _ in range(150):
            centre = np.array([.5 + rng.uniform(-.08, .08), table_y + rng.uniform(-.08, .08), .32])
            yaw = rng.uniform(-.8, .8)
            rgb, depth, world = render(camera_x, centre, yaw)
            try:
                found = estimate_primitive(rgb, depth, K, np.zeros(5), world, cube)
            except ValueError as error:
                refused.append(str(error))
                continue
            errors.append(np.linalg.norm(np.array(found['position']) - centre))
            turn = Rotation.from_quat(np.roll(found['orientation_wxyz'], -1)).as_euler('xyz')[2] - yaw
            headings.append(abs((turn + np.pi / 4) % (np.pi / 2) - np.pi / 4))
        print('camera x %.2f table y %+.2f: %d/150 accepted, worst %.1f mm, %.1f deg %s' % (
            camera_x, table_y, len(errors), 1000 * max(errors), np.degrees(max(headings)), sorted(set(refused))))
