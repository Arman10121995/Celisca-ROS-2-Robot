"""Estimate planar base pose from a known table's full front face in one scan."""
import math

import numpy as np

from .sim_frames import yaw_of


def table_pose(scan, mount, table, goal, *, radius=.18, require_frontal=False):
    """Match the two ends of the requested edge. No base odometry is used.

    The expected facing direction disambiguates the four edges of the box.
    In the local approach region the sensor must see the whole face and
    both adjacent background rays. Reject partial or ambiguous views.
    """
    if table.shape != 'box' or not 0. < scan.angle_increment <= .02:
        raise ValueError('Need a box support and a high-resolution planar scan')
    heading = goal['yaw']
    normal = np.array([math.cos(heading), math.sin(heading)])
    tangent = np.array([-normal[1], normal[0]])
    axis = heading - yaw_of(table.quaternion)
    if abs(math.sin(2 * axis)) > 1e-5:
        raise ValueError('Dock must face a table edge')
    depth, width = table.size[:2] if abs(math.cos(axis)) > .5 else table.size[1::-1]
    center = np.array(table.position[:2]) - normal * depth / 2
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    good = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= min(1.6, scan.range_max))
    indices = np.flatnonzero(good)
    # A range jump separates surfaces even in a room with a back wall.
    cuts = np.flatnonzero((np.diff(indices) != 1) | (np.abs(np.diff(ranges[indices])) > .08)) + 1
    matches = []
    for group in np.split(indices, cuts):
        if len(group) < 30 or group[0] == 0 or group[-1] == len(ranges) - 1:
            continue
        a = angles[group] + yaw_of(mount[1])
        points = ranges[group, None] * np.column_stack((np.cos(a), np.sin(a)))
        mean = points.mean(axis=0)
        centered = points - mean
        _, vectors = np.linalg.eigh(centered.T @ centered)
        along = vectors[:, 1]
        if along @ (points[-1] - points[0]) < 0:
            along = -along
        toward = np.array([along[1], -along[0]])
        distance = float(mean @ toward)
        if distance <= 0 or np.max(np.abs(centered @ toward)) > .003:
            continue
        outside = ranges[[group[0] - 1, group[-1] + 1]]
        if not np.all(outside > ranges[group[[0, -1]]] + .05):
            continue
        # Each true endpoint lies between the last hit and the next
        # ray. Intersect the two possible centre intervals. Near a corner
        # the near endpoint constrains lateral position far better.
        first, last = points[[0, -1]] @ along
        # During the handoff turn the laser can still be beyond a corner.
        # A few isolated views then separate the front from the side, but
        # the next scan can merge them again. Acquire only when the laser's
        # perpendicular projection falls between the two measured ends.
        if require_frontal and not first <= 0. <= last:
            continue
        left = distance * math.tan(math.atan2(first, distance) - scan.angle_increment)
        right = distance * math.tan(math.atan2(last, distance) + scan.angle_increment)
        lo = max(left + width/2, last - width/2)
        hi = min(first + width/2, right - width/2)
        if lo > hi + .002 or hi - lo > .018:
            continue
        offset = np.asarray(mount[0][:2])
        position = center - normal * (distance + offset @ toward) - tangent * ((lo + hi)/2 + offset @ along)
        yaw = heading - math.atan2(toward[1], toward[0])
        delta = position - (goal['x'], goal['y'])
        # Wider search along the normal during run-up and retreat only.
        # Keep the lateral gate narrow to reject neighbouring tables.
        if (np.linalg.norm(delta) > radius or abs(delta @ tangent) > .18
                or delta @ normal > .08 or toward[0] < .65):
            continue
        matches.append(dict(pose=[*map(float, position), math.atan2(math.sin(yaw), math.cos(yaw))],
                            beams=len(group), span_m=round(float(last - first), 5),
                            lateral_interval_m=round(max(0., float(hi - lo)), 5)))
    if len(matches) != 1:
        raise ValueError(f'Expected one complete {table.name} edge, found {len(matches)}')
    return matches[0]


def pickup_pose(scan, mount, table, goal, reference):
    """Refine the stopped pickup fit using a perpendicular face of the other table.

    The first table determines heading and distance. Its endpoints quantize
    lateral position to a beam interval. Intersect the other table's near
    face with the same scan to resolve position within that interval.
    """
    fit = table_pose(scan, mount, table, goal, require_frontal=True)
    heading = goal['yaw']
    normal = np.array([math.cos(heading), math.sin(heading)])
    tangent = np.array([-normal[1], normal[0]])
    axis = heading - yaw_of(reference.quaternion)
    if (reference.name == table.name or reference.shape != 'box'
            or abs(math.sin(2 * axis)) > 1e-5):
        raise ValueError('Need a second table with a perpendicular reference face')
    width, depth = reference.size[:2] if abs(math.cos(axis)) > .5 else reference.size[1::-1]
    x, y, yaw = fit['pose']
    c, s = math.cos(yaw), math.sin(yaw)
    origin = np.array([x, y]) + np.array([[c, -s], [s, c]]) @ mount[0][:2]
    center = np.asarray(reference.position[:2])
    side = (origin - center) @ tangent
    if abs(side) <= depth / 2:
        raise ValueError('Reference face is not visible from this side')
    plane = math.copysign(depth / 2, side)
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw + yaw_of(mount[1])
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    points = origin - center + ranges[valid, None] * np.column_stack(
        (np.cos(angles[valid]), np.sin(angles[valid])))
    along = points @ normal
    errors = plane - points @ tangent
    # Stay away from corners. Require one continuous, flat group of beams.
    # An obstacle in front of the reference must not shift the arm target.
    bound = fit['lateral_interval_m'] / 2 + .003
    hits = (np.abs(along) < width / 2 - .025) & (np.abs(errors) <= bound)
    indices = np.flatnonzero(valid)[hits]
    if (len(indices) < 12 or np.any(np.diff(indices) != 1)
            or np.ptp(along[hits]) < .25 or np.ptp(errors[hits]) > .003):
        raise ValueError('No continuous perpendicular laser reference for pickup')
    shift = float(np.median(errors[hits]))
    fit.update(edge_pose=fit['pose'], pose=[*map(float, np.array([x, y]) + shift*tangent), yaw],
               reference=reference.name, reference_beams=len(indices),
               reference_span_m=float(np.ptp(along[hits])), lateral_correction_m=shift)
    return fit
