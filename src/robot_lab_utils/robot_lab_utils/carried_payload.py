"""Plan a conservative load envelope from camera and encoder observations."""
import math

import numpy as np


# Keep the existing transport allowance outside the measurement margin.
TRANSPORT_M = .030
MIN_MARGIN_M = .015
MAX_MARGIN_M = .025
SIDES = 16


def _vector(values, length):
    result = np.asarray(values, dtype=float)
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError('Expected a finite payload measurement')
    return result


def _tool_transform(pose):
    position, rotation = pose
    rotation = np.asarray(rotation, dtype=float)
    if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0.)
            or np.linalg.det(rotation) <= 0.):
        raise ValueError('Invalid measured tool rotation')
    return _vector(position, 3), rotation


def encoder_center(camera_center, close_tcp, current_tcp, base):
    """Where the camera-observed object would be if rigidly held.

    All poses use the same fixed pickup scene. Its base never follows the
    moving simulator, so translation and turns cannot appear as arm drift.
    The separate pad and object checks are still needed to detect slip.
    """
    observed = _vector(camera_center, 3)
    close, grip = _tool_transform(close_tcp)
    tool, rotation = _tool_transform(current_tcp)
    x, y, z, yaw = _vector(base, 4)
    offset = grip.T @ (observed - close)
    center = tool + rotation @ offset
    c, s = math.cos(yaw), math.sin(yaw)
    center_base = np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]]) @ (center - [x, y, z])
    if not np.isfinite(center_base).all():
        raise ValueError('Nonfinite encoder projection')
    return center_base


def payload_envelope(camera_center, position_bound, close_tcp, lift_tcp, base, size):
    """Project the camera centre through the measured close and lifted tool frames.

    Both tool poses are from the same private scene anchored by the stopped
    laser fit. No simulated body pose or planned gripper target is an input.
    Bound all rotations of the object by its box diagonal, including a can
    rolling between the pads. Use a circumscribed polygon to preserve the
    required clearance between vertices.
    """
    observed = _vector(camera_center, 3)
    dimensions = _vector(size, 3)
    if np.any(dimensions <= 0.):
        raise ValueError('Expected positive payload dimensions')
    if (not isinstance(position_bound, (float, np.floating, int)) or isinstance(position_bound, bool) or not math.isfinite(position_bound)
            or not 0. <= position_bound <= MAX_MARGIN_M / 2):
        raise ValueError('Camera uncertainty exceeds the loaded footprint budget')
    margin = max(MIN_MARGIN_M, 2 * float(position_bound))
    center_base = encoder_center(observed, close_tcp, lift_tcp, base)
    radius = float(np.linalg.norm(dimensions) / 2) + margin + TRANSPORT_M
    angles = np.arange(SIDES) * (2 * math.pi / SIDES)
    ring = np.column_stack((np.cos(angles), np.sin(angles))) * (radius / math.cos(math.pi / SIDES))
    return dict(center_base_m=center_base.tolist(), rise_m=float(center_base[2] + base[2] - observed[2]),
                radius_m=radius, margin_m=margin, transport_m=TRANSPORT_M,
                bounds_xy_m=(ring + center_base[:2]).tolist())


def covers_payload(polygon, center, radius):
    """Check clearance to every edge of a finite, counterclockwise convex Nav2 hull."""
    points = np.asarray(polygon, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 2 or not 3 <= len(points) <= 256
            or not np.isfinite(points).all() or not math.isfinite(radius) or radius <= 0.):
        return False
    edges = np.roll(points, -1, axis=0) - points
    length = np.linalg.norm(edges, axis=1)
    if np.any(length < 1e-8):
        return False
    normals = np.column_stack((-edges[:, 1], edges[:, 0])) / length[:, None]
    # Reject concave or self-crossing records, even if a small circle
    # happens to be inside every reported edge.
    if np.any(np.sum(normals[:, None, :] * (points[None, :, :] - points[:, None, :]), axis=2) < -1e-6):
        return False
    distance = np.sum(normals * (_vector(center, 2) - points), axis=1)
    # The outgoing coordinates are float32 geometry_msgs/Point32.
    return bool(np.all(distance >= radius - 1e-6))
