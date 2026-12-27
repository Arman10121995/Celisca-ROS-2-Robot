"""Conservative rasterization preserves actual slice height, pose and cell overlap."""
import math
import importlib.util
from pathlib import Path

import pytest

import numpy as np

from robot_lab_utils.occupancy_slice import primitive_slice_cells, terrain_slice_polygons


def box(position, size, yaw=0.):
    return {'type':'box','size':size,'position':position,
            'orientation':[math.cos(yaw/2),0.,0.,math.sin(yaw/2)]}


def test_floor_below_slice_is_free():
    assert primitive_slice_cells(box([0,0,-.1],[20,20,.2]),[30,30],.1,.3) is None


def test_exact_cell_overlap_and_translation():
    assert primitive_slice_cells(box([1,0,.5],[1,1,1]),[10,10],.5,.3) == (10,8,13,11)


def test_rotated_wall_bounds_are_conservative():
    cells = primitive_slice_cells(box([0,0,.5],[4,.2,1],math.pi/4),[10,10],.1,.3)
    assert cells == (35,35,64,64)
    assert primitive_slice_cells(box([0,0,.5],[4,.2,1]),[10,10],.1,.3) == (29,48,70,50)


def test_sphere_and_cylinder_use_real_dimensions():
    common={'position':[0,0,1],'orientation':[1,0,0,0]}
    assert primitive_slice_cells(dict(common,type='sphere',size=[.2]),[10,10],.1,.3) is None
    assert primitive_slice_cells(dict(common,type='cylinder',size=[.2,2]),[10,10],.1,.3) == (47,47,52,52)


def test_unknown_geometry_cannot_silently_become_free():
    with pytest.raises(ValueError,match='Unsupported primitive'):
        primitive_slice_cells({'type':'mesh','size':[1,1,1]},[10,10],.1,.3)


def test_terrain_slope_is_clipped_at_actual_height():
    vertices = [[0,0,0], [2,0,2], [0,2,0]]
    polygons = terrain_slice_polygons(vertices, [[0,1,2]], 1.)
    assert len(polygons) == 1
    assert {tuple(p) for p in polygons[0]} == {(1.,0.), (2.,0.), (1.,1.)}


def test_disconnected_hills_do_not_create_a_barrier_between_them():
    vertices = [[-3,0,2],[-2,0,2],[-3,1,2], [2,0,2],[3,0,2],[3,1,2]]
    polygons = terrain_slice_polygons(vertices, [[0,1,2],[3,4,5]], 1.)
    assert len(polygons) == 2
    assert polygons[0][:,0].max() < -1
    assert polygons[1][:,0].min() > 1
    assert terrain_slice_polygons(vertices, [[0,1,2],[3,4,5]], 3.) == []


def test_terrain_projection_uses_world_height_after_rotation():
    # A rotated/translated triangle whose local elevation would all be zero.
    vertices = np.array([[4,5,0], [4,7,2], [3,5,0.]])
    polygon, = terrain_slice_polygons(vertices, [[0,1,2]], 1.)
    assert {tuple(p) for p in polygon} == {(4.,6.),(4.,7.),(3.5,6.)}


def test_invalid_terrain_cannot_silently_become_free():
    with pytest.raises(ValueError, match='finite XYZ'):
        terrain_slice_polygons([[0,0,float('nan')]], [[0,0,0]], .3)


def map_generator():
    pytest.importorskip('ament_index_python', reason='Generate Map tool needs sourced ROS package paths')
    pytest.importorskip('trimesh')
    spec = importlib.util.spec_from_file_location('map_generator',
        Path(__file__).resolve().parents[2]/'robot_lab_maps/tools/generate_occupancy_map.py')
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    return generator


def test_open_mesh_wall_remains_an_occupancy_barrier(tmp_path):
    """A non-watertight source wall must block the slice, including its ends."""
    generator = map_generator()
    trimesh = pytest.importorskip('trimesh')
    mesh = trimesh.Trimesh(vertices=[[-2,0,0],[2,0,0],[2,0,1],[-2,0,1]],
        faces=[[0,1,2],[0,2,3]], process=False)
    path = tmp_path/'open-wall.stl'
    mesh.export(path)
    shape = dict(type='mesh', mesh=str(path), scale=[1,1,1],
        position=[3,4,0], orientation=[math.sqrt(.5),0,0,math.sqrt(.5)])
    segments, bounds = generator.slice_mesh(shape, .3, .1)
    points = np.concatenate(segments)
    assert points[:,0] == pytest.approx(np.full(len(points),3.))
    assert points[:,1].min() == pytest.approx(2.)
    assert points[:,1].max() == pytest.approx(6.)
    assert points[:,2] == pytest.approx(np.full(len(points),.3))
    assert np.sum([np.linalg.norm(s[1]-s[0]) for s in segments]) == pytest.approx(4.)
    assert generator.slice_mesh(shape, 1.5, .1)[0] == []


def test_mesh_outline_covers_only_the_cells_it_passes_through():
    cells = map_generator().segment_cells
    assert cells([2.2,5.7],[5.1,5.7]) == [(2,5),(3,5),(4,5),(5,5)]
    assert cells([5.1,5.7],[2.2,5.7]) == [(5,5),(4,5),(3,5),(2,5)]
    assert cells([2.2,3.1],[2.3,3.2]) == [(2,3)]
    assert cells([1.5,1.5],[1.5,1.5]) == [(1,1)]


@pytest.mark.parametrize('end', [(9.,9.), (9.3,4.1), (3.2,9.9), (-6.4,3.3)])
def test_mesh_outline_blocks_a_diagonal_step(end):
    cells = map_generator().segment_cells((0.,0.), end)
    assert all(abs(a[0]-b[0])+abs(a[1]-b[1]) == 1 for a,b in zip(cells,cells[1:]))


def test_surfaces_inside_an_open_shape_are_drawn_but_not_solid_cores():
    hidden = map_generator().hidden_surfaces
    mask = np.zeros((9,14),bool)
    mask[1:8,1] = mask[1:8,5] = mask[1,1:6] = mask[7,1:6] = True   # closed shelf
    mask[3,1:6] = True                                              # panel inside it
    mask[2:7,8:13] = True                                           # solid block
    image = np.full(mask.shape,254,np.uint8)
    image[1:8,1:6] = image[2:7,8:13] = 205
    outline = mask.copy(); outline[3,2:5] = False; outline[3:6,9:12] = False
    image[outline] = 0
    found = hidden(mask,image[::-1])[::-1]
    assert {tuple(c) for c in np.argwhere(found)} == {(3,2),(3,3),(3,4)}


def test_office_map_shows_the_panels_inside_the_coffee_table():
    from PIL import Image
    folder = Path(__file__).resolve().parents[2]/'robot_lab_maps/maps/simple_office/maps'
    grid = np.asarray(Image.open(folder/'map.pgm'))[::-1]
    # Where the lidar hits the inner panels, at about x -0.05 m (origin -3.8, -4.2).
    for y in (-1.05,-1.41):
        row, column = round((y+4.2)/.05-.5), round((-.05+3.8)/.05-.5)
        assert (grid[row-1:row+2,column-1:column+2] == 0).any()


def test_office_map_draws_each_surface_where_the_lidar_sees_it():
    """No face of the coffee table lies more than a cell from its mesh."""
    from PIL import Image
    import yaml
    folder = Path(__file__).resolve().parents[2]/'robot_lab_maps/maps/simple_office/maps'
    meta = yaml.safe_load((folder/'map.yaml').read_text())
    grid = np.asarray(Image.open(folder/'map.pgm'))[::-1] == 0
    y, x = np.nonzero(grid)
    x = meta['origin'][0]+(x+.5)*meta['resolution']
    y = meta['origin'][1]+(y+.5)*meta['resolution']
    table = (abs(x) < .8)&(y < -.6)
    # Mesh bounds at the pose in simple_office.world, half a cell each side.
    assert x[table].min() == pytest.approx(-.338,abs=.026)
    assert x[table].max() == pytest.approx(.330,abs=.026)
    assert y[table].min() == pytest.approx(-2.157,abs=.026)
    assert y[table].max() == pytest.approx(-.830,abs=.026)
