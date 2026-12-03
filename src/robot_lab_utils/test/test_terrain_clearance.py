import math

from robot_lab_utils.heightfield import TerrainClearance


def test_direct_fetch_checks_swept_width_and_terrain_seams(tmp_path):
    image = tmp_path / 'terrain.pgm'
    image.write_text('P2\n8 8\n10\n' + '\n'.join(['1 1 1 1 1 1 10 10'] * 8) + '\n')
    shape = {'model': 'sampled', 'heightmap': str(image), 'position': [0., 0., 0.],
             'orientation': [1., 0., 0., 0.], 'size': [8., 8., 1.]}
    guard = TerrainClearance(shape)

    assert guard.obstruction((-2., -2.), (0., 2.), .3) is None
    assert guard.obstruction((1.05, -2.), (1.05, 2.), .1) is None
    assert guard.obstruction((1.05, -2.), (1.05, 2.), .35) == 'sampled terrain grade'
    assert guard.obstruction((2., 0.), (2., 0.), .15) == 'sampled terrain grade'
    assert guard.obstruction((-4., 0.), (0., 0.), .3) == 'sampled terrain edge'
    assert guard.obstruction((-5., -2.), (-5., 2.), .3) is None

    # A configured chassis grade applies in metres per metre in the local
    # raster at a yawed and translated world pose.
    shape.update(position=[10., 5., .5], orientation=[math.sqrt(.5), 0., 0., math.sqrt(.5)])
    assert TerrainClearance(shape).obstruction((10., 7.), (10., 7.), .15) == 'sampled terrain grade'
    assert TerrainClearance(shape, 45.).obstruction((10., 7.), (10., 7.), .15) is None
