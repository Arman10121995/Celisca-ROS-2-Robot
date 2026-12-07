"""V5: the px4_iris Isaac launch and registry edits, applied by run_round.sh under the lock (no queue running)."""
from pathlib import Path
root = Path('/workspace/molar/ros_ws/bumperbot_ws')
p = root/'src/robot_lab_bringup/launch/simulated_robot.launch.py'; s = p.read_text()
old = """                # MuJoCo or PyBullet Iris plant through PX4's simulator interface (no camera yet).
                if _launch_value(context, 'simulator') not in ('mujoco', 'pybullet'):
                    raise RuntimeError('px4_iris flies in MuJoCo or PyBullet; the Gazebo drone is px4_x500')"""
new = """                # MuJoCo, PyBullet or Isaac Iris plant through PX4's simulator interface (no camera yet).
                if _launch_value(context, 'simulator') not in ('mujoco', 'pybullet', 'isaac'):
                    raise RuntimeError('px4_iris flies in MuJoCo, PyBullet or Isaac; the Gazebo drone is px4_x500')"""
assert old in s; p.write_text(s.replace(old, new))
p = root/'src/robot_lab_robots/config/robots.yaml'; s = p.read_text()
old = """    # PyBullet: the same plant with PyBullet physics (px4_pybullet_plant.py, 2026-12-07).
    supported_simulators: [mujoco, pybullet]"""
new = """    # PyBullet: the same plant with PyBullet physics (px4_pybullet_plant.py, 2026-12-07).
    # Isaac: the same plant with Isaac Sim physics (px4_isaac_plant.py, 2026-12-08).
    supported_simulators: [mujoco, pybullet, isaac]"""
assert old in s; p.write_text(s.replace(old, new))
p = root/'src/robot_lab/robot_lab_registry/config/robots.yaml'; s = p.read_text()
i = s.index('px4_iris'); j = s.index('supported_simulators: [mujoco, pybullet]', i)
s = s[:j] + 'supported_simulators: [mujoco, pybullet, isaac]' + s[j + len('supported_simulators: [mujoco, pybullet]'):]
p.write_text(s)
print('applied')
