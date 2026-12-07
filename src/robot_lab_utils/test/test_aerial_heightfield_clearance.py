"""Heightfield clearance for the aerial planner (V9 terrain flight, 2026-12-07).

The planner measured heightfields with a trimesh nearest-point query and a ray
per sample; a route over one ridge took 550 s against its 25 s budget. The
grid clearance must agree with that exact measure near the surface, keep the
sign below it, and never exceed the true distance above it.
"""
import math

import numpy as np
import pytest

trimesh = pytest.importorskip('trimesh')

from robot_lab_utils.aerial_planning import (  # noqa: E402
    HEIGHTFIELD_CLEARANCE_CAP, HEIGHTFIELD_EXACT_WINDOW, HeightfieldGrid, StaticScene)


def _grid(samples=33, size=10., relief=3.):
    """Vertices and faces in heightfield_grid's layout (row 0 is maximum y)."""
    rng = np.random.default_rng(5)
    cell = size / samples
    xs = (np.arange(samples) + .5) * cell - size / 2
    ys = size / 2 - (np.arange(samples) + .5) * cell
    gx, gy = np.meshgrid(xs, ys)
    heights = relief * (.5 + .3 * np.sin(gx) * np.cos(.7 * gy)) + rng.uniform(0., .2, gx.shape)
    vertices = np.column_stack([gx.ravel(), gy.ravel(), heights.ravel()])
    index = np.arange(samples * samples).reshape(samples, samples)
    tl, tr, bl, br = index[:-1, :-1].ravel(), index[:-1, 1:].ravel(), index[1:, :-1].ravel(), index[1:, 1:].ravel()
    faces = np.vstack([np.column_stack([tl, bl, br]), np.column_stack([tl, br, tr])])
    return vertices, faces


def test_grid_clearance_matches_the_mesh_near_the_surface_and_bounds_it_above():
    vertices, faces = _grid()
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
    grid = HeightfieldGrid(vertices)
    rng = np.random.default_rng(1)
    for _ in range(1500):
        x, y = rng.uniform(-6.5, 6.5, 2)
        surface = grid.height(x, y)
        z = (surface if surface is not None else 1.5) + rng.uniform(-1., 3.5)
        point = np.array([x, y, z])
        _, distance, _ = mesh.nearest.on_surface([point])
        distance = float(distance[0])
        value = grid.clearance(point)
        if surface is not None and z < surface:
            assert value < 0 and abs(value) == pytest.approx(min(distance, HEIGHTFIELD_EXACT_WINDOW), abs=1e-7)
        elif distance < HEIGHTFIELD_EXACT_WINDOW:
            assert value == pytest.approx(distance, abs=1e-7)
        else:
            assert HEIGHTFIELD_EXACT_WINDOW - 1e-9 <= value <= min(distance, HEIGHTFIELD_CLEARANCE_CAP) + 1e-9


def test_surface_height_follows_the_grid_triangles():
    vertices, faces = _grid()
    mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
    grid = HeightfieldGrid(vertices)
    for x, y in np.random.default_rng(2).uniform(-4.8, 4.8, (200, 2)):
        hits, _, _ = mesh.ray.intersects_location([[x, y, 20.]], [[0., 0., -1.]], multiple_hits=False)
        assert grid.height(x, y) == pytest.approx(hits[0, 2], abs=1e-7)
    assert grid.height(9., 0.) is None


def test_segment_accepts_a_short_rest_inside_the_free_ball():
    class Open:
        calls = 0

        def clearance(self, position):
            self.calls += 1
            return 5.
    scene = Open()
    assert StaticScene.segment(scene, (0., 0., 0.), (0., 0., 3.), .7, math.inf, lambda: False)
    assert scene.calls == 1
