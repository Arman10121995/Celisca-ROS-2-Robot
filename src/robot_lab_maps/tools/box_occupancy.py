"""Occupancy map of a rectangular arena, shared by the arena generators.

A cell is occupied when its centre lies inside a box, so every drawn face is
within half a cell of the face the lidar sees.  A padded or shifted face
moves AMCL's estimate by the same amount.
"""
from math import ceil, floor

OCCUPIED = 0
FREE = 254
MARGIN = 1.0  # keeps the outer walls fully inside the image


def cell_span(low, high, origin, resolution, count):
    """First and last cell of [low, high]; a thinner box keeps one cell."""
    first = ceil((low - origin) / resolution - .5 - 1e-6)
    last = floor((high - origin) / resolution - .5 + 1e-6)
    if last < first:
        first = last = floor(((low + high) / 2 - origin) / resolution)
    return max(0, first), min(count - 1, last)


def build_occupancy(min_xy, max_xy, boxes, resolution):
    """Rasterize boxes onto a PGM and return (pgm_bytes, map_yaml_text)."""
    x0, y0 = min_xy[0] - MARGIN, min_xy[1] - MARGIN
    cols = round((max_xy[0] + MARGIN - x0) / resolution)
    rows = round((max_xy[1] + MARGIN - y0) / resolution)
    grid = [bytearray([FREE]) * cols for _ in range(rows)]  # row 0 = south
    for b in boxes:
        c0, c1 = cell_span(b.cx - b.hx, b.cx + b.hx, x0, resolution, cols)
        r0, r1 = cell_span(b.cy - b.hy, b.cy + b.hy, y0, resolution, rows)
        for r in range(r0, r1 + 1):
            for c in range(c0, c1 + 1):
                grid[r][c] = OCCUPIED
    # The image starts at the north edge; nav2's origin is the south-west corner.
    pgm = f"P5\n{cols} {rows}\n255\n".encode("ascii") + b"".join(reversed(grid))
    map_yaml = (
        f"image: map.pgm\n"
        f"mode: trinary\n"
        f"resolution: {resolution:.3f}\n"
        f"origin: [{x0:.3f}, {y0:.3f}, 0.000000]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    return pgm, map_yaml
