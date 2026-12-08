"""R10.7: let lab_amphibious run on Isaac (marine launch branch and robot profile). Applied by run_round.sh under the lock,
with no other queue running (launch files are symlink-installed)."""
from pathlib import Path
root = Path('/workspace/molar/ros_ws/bumperbot_ws')
p = root/'src/robot_lab_bringup/launch/marine_simulator.launch.py'; s = p.read_text()
old = "    if amphibious and value('simulator') in ('mujoco','pybullet'):"
new = "    if amphibious and value('simulator') in ('mujoco','pybullet','isaac'):"
assert old in s; s = s.replace(old, new)
old = "        if backend=='mujoco':args.update(physics_timestep='.002',robot_package=robot_profile['package'],robot_xacro=robot_profile['xacro'])\n        else:args.update(physics_rate='500.')"
new = ("        if backend=='mujoco':args.update(physics_timestep='.002',robot_package=robot_profile['package'],robot_xacro=robot_profile['xacro'])\n"
       "        elif backend=='isaac':\n"
       "            # 120 Hz: the wheel servos and suspension springs are implicit PhysX drives there (isaac_runtime).\n"
       "            args.update(physics_rate='120.',left_wheel_joint='',right_wheel_joint='',\n"
       "                        robot_package=robot_profile['package'],robot_xacro=robot_profile['xacro'])\n"
       "        else:args.update(physics_rate='500.')")
assert old in s; s = s.replace(old, new); p.write_text(s)
p = root/'src/robot_lab_robots/config/robots.yaml'; s = p.read_text()
old = """    # MuJoCo/PyBullet: the ported AmphibiousDrive/Buoyancy in the robot spawner (R10.7 2026-11-21).
    supported_simulators:
    - gazebo
    - mujoco
    - pybullet
"""
new = """    # MuJoCo/PyBullet: the ported AmphibiousDrive/Buoyancy in the robot spawner (R10.7 2026-11-21).
    # Isaac: the same plant in the Isaac runtime (R10.7 2026-12-08).
    supported_simulators:
    - gazebo
    - mujoco
    - pybullet
    - isaac
"""
assert old in s; s = s.replace(old, new); p.write_text(s)
print('applied')
