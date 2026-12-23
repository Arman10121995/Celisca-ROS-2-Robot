"""On PYTHONPATH, makes the MuJoCo spawner weigh robots as it did before December 23: the base inertia of an empty
base_footprint root, and of a fixed link without <inertial>, inferred from its shapes. For the 'before' cells only."""
try:
    from robot_lab_utils import urdf_inertia

    def _inferred(urdf):
        raise ValueError('comparison round: the base inertia as before December 23')
    urdf_inertia.fixed_root_inertial = _inferred
    urdf_inertia.mujoco_source_mass = lambda urdf, mass=1e-4: urdf
except ImportError:
    pass
