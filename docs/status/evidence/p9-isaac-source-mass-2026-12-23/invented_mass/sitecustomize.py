"""On PYTHONPATH, makes the Isaac spawner leave masses out as it did before December 23, so PhysX chooses one for
every link with shapes but no <inertial>. For the 'before' cells only."""
try:
    from robot_lab_utils import urdf_inertia
    urdf_inertia.isaac_source_mass = lambda urdf, mass=1e-4: urdf
except ImportError:
    pass
