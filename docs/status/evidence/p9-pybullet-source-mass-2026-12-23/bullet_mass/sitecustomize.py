"""On PYTHONPATH, makes the PyBullet spawner load robots as it did before P9: Bullet's 1 kg for every link without
<inertial>. For the 'before' half of run_round.sh only."""
try:
    from robot_lab_utils import urdf_inertia
    urdf_inertia.bullet_source_mass = lambda urdf, root_mass=1e-6: (urdf, [])
except ImportError:
    pass
