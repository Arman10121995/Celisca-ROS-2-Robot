"""Train legged-robot policies in MuJoCo, in the lab's deployable contract.

The environment steps many copies of one robot model in parallel with
``mujoco.rollout`` (C threads), from the same URDF, mesh staging and in-step
PD actuators that the MuJoCo bridge uses (robot_lab_mujoco), so a policy
trained here sees the plant it is later run on.  Each robot trains in the
observation/action/PD contract of its provisioned rl_sar policy
(legged_policy.PolicyContract): same joint order, default pose, action
scale, kp/kd, torque limits, ``dt`` and decimation.  Only the observation
terms differ: no history and no linear velocity (not measured on the
robot), i.e. ``ang_vel, gravity_vec, commands, dof_pos, dof_vel, actions``.
An exported policy is therefore an ordinary policy directory
(base.yaml, config.yaml, source.json, policy.onnx) that
``legged_policy:=<directory>`` runs in MuJoCo, Gazebo and Isaac.

Tasks (TASKS) are command distributions plus reward terms, in the style of
legged_gym: ``walk`` (velocity tracking), ``turn_in_place`` (yaw rate with
the base held in place), ``stand`` (hold the default pose upright),
``push_recovery`` (stand while being pushed) and ``get_up`` (episodes start
from collapsed poses settled in physics, on the side, back or belly with
random joints; reward uprightness, then standing height, then the default
pose; a fall does not end the episode).

Options for transfer beyond the nominal plant (all off by default):
``Randomization`` (floor friction, added base mass and motor strength, one
of K model variants per episode), ``terrain='rough'`` (a smooth random
heightfield, flat around the spawn), ``terrain='stairs'`` (pyramid stairs
of 0.3 m treads rising from a flat spawn), ``terrain='slopes'`` (smooth
hills up to ``slope_deg``, most episodes starting on a slope) and ``obs_noise`` (legged_gym's
per-term observation noise) and ``latency_s`` (an actuation delay drawn
per episode, 0 to ``latency_s``: the previous targets hold for that many
physics substeps of each policy step, at most one policy step).
``set_terrain_level(level)`` (0–1) rewrites the heightfield of every model
copy: rough relief scales with the level, stair rise goes from 2 cm to
``STAIR_MAX_RISE_M``, the steepest slope from level to ``slope_deg``. The
trainer's curriculum drives it.

This is a training tool, not an evaluation of any robot: a trained policy
needs its own measured runs before any claim.
"""
from __future__ import annotations

import math
import os
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional

import numpy as np

from .legged_policy import (HEIGHT_SCAN, POLICY_PROFILES, PolicyContract, default_policy_for, gait_phase,
                            height_scan_points, height_scan_term, height_scan_world, mujoco_pd_config)

# Robots with a provisioned template policy that this trainer supports: the
# quadrupeds, the wheel-legged Go2W (wheel joints take velocity targets, as
# in deployment) and the G1 humanoid.  All five templates have the same
# student observation layout. Deployed templates may have history or a
# different term order; policy_config writes the fresh student's own layout.
TRAINABLE = {profile: name for name, profile in POLICY_PROFILES.items()
             if name in ('a1_legged_gym', 'b2_robot_lab', 'go2_himloco', 'go2w_robot_lab',
                         'g1_robomimic_locomotion')}

# Berkeley Humanoid Lite trains in a template generated from its vendored
# upstream config (bhl_training.write_template), not a provisioned policy.
TRAINABLE['berkeley_humanoid_lite_sim'] = 'bhl_policy_humanoid'

# Robots without a provisioned policy train in a template from a published
# open-source configuration (legged_templates; ANYmal from legged_gym).
from .legged_templates import TEMPLATES as _TEMPLATES  # noqa: E402
TRAINABLE.update({profile: spec['name'] for profile, spec in _TEMPLATES.items()})


def robot_profiles():
    """Robot profiles: robots.yaml plus installed external assets (asset_*)."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    data = yaml.safe_load(open(os.path.join(get_package_share_directory('robot_lab_robots'), 'config', 'robots.yaml')))
    try:
        from robot_lab_utils.installed_assets import merge_installed_profiles
        data = merge_installed_profiles(data, 'robots')
    except ImportError:
        pass
    return data['robots']

# Leaf bodies with these names are the feet (the Go2W wheels, the G1 ankle
# roll links); without any, the leaf bodies with a collision sphere are.
FOOT_NAME = re.compile(r'foot$|ankle|ank_roll', re.IGNORECASE)
# Published walk weights for provisioned robots the shared ones do not fit. The
# 60 kg B2 would drown in the Go2-sized torque penalty: robot_lab's own weights
# (config/quadruped/unitree_b2/rough_env_cfg.py), its stand_still at the ANYmal's -0.5.
# base_height is the lab's: without it run r2 walked 0.15 m low and squatted when it
# stopped (2026-12-27 hill missions). 0.15 m low now costs 0.9 of the 4.5 for tracking.
# The Go2's and A1's networks walked at two thirds of standing height: the same share
# of their 1.5 for tracking.
WALK_REWARDS = {'unitree_b2': dict(tracking_lin_vel=3.0, tracking_ang_vel=1.5, torques=-1e-5, dof_acc=-1e-7,
                                   stand_still_without_cmd=-0.5, base_height=-40.0),
                'unitree_go2': dict(base_height=-40.0), 'unitree_a1': dict(base_height=-40.0)}
DEVIATION_JOINT = re.compile(r'hip_yaw|hip_roll|ankle_roll|shoulder|elbow')
ARM_JOINT = re.compile(r'shoulder|elbow|wrist')
TRUNK_JOINT = re.compile(r'waist|hip_yaw|hip_roll')
# Whole fields of the walk task for provisioned robots, as a template's walk_task. The G1's
# are Unitree's own for its 29 joints (unitreerobotics/unitree_rl_lab at 4960b847, Apache-2.0,
# tasks/locomotion/robots/g1/29dof/velocity_env_cfg.py). With the quadruped weights run
# g1_walk_r1 never followed a command. Differences: action_rate is unitree_rl_gym's -0.01,
# torques stand in for their energy term, turns reach 1 rad/s instead of 0.2, and their
# joint-limit, foot-clearance and body-contact terms are left out.
WALK_TASKS = {'unitree_g1_29dof': dict(
    lin_vel_x=(-0.5, 1.0), lin_vel_y=(-0.3, 0.3), gait_hz=1.25,
    rewards=dict(tracking_lin_vel=1.0, tracking_ang_vel=0.5, alive=0.15, lin_vel_z=-2.0, ang_vel_xy=-0.05,
                 orientation=-5.0, base_height=-10.0, torques=-1e-5, dof_acc=-2.5e-7, action_rate=-0.01,
                 arm_deviation=-0.1, trunk_deviation=-1.0, gait_contact=0.5, feet_slide=-0.2, termination=-10.0))}
BIPED_AIR_TIME_S = 0.5

OBSERVATIONS = ['ang_vel', 'gravity_vec', 'commands', 'dof_pos', 'dof_vel', 'actions']


@dataclass
class Task:
    """Command distribution and reward weights (per second; scaled by the policy period)."""
    name: str
    description: str
    lin_vel_x: tuple = (0.0, 0.0)
    lin_vel_y: tuple = (0.0, 0.0)
    ang_vel_z: tuple = (0.0, 0.0)
    min_ang_vel_z: float = 0.0        # |wz| sampled at least this (turning tasks)
    resample_s: float = 10.0
    push_interval_s: float = 0.0
    push_velocity: float = 0.0
    rewards: Dict[str, float] = field(default_factory=dict)
    reset: str = 'standing'          # 'fallen': start from settled collapsed poses
    terminate_on_fall: bool = True
    air_time_target_s: float = 0.5   # feet_air_time pays for swings longer than this
    tracking_variance: float = 0.25  # legged_gym's tracking_sigma: standing at 0.25 m/s still earns 78 %
    single_axis: float = 0.0         # share of walk commands reduced to one axis (pure turns, sideways)
    slow_share: float = 0.0          # share of walk commands scaled to 15-50 %, against a dead band
    # Gait clock of a biped: observed as 'phase', and gait_contact pays for each foot
    # that is in the air during its GAIT_SWING share of the cycle and down otherwise.
    gait_hz: float = 0.0
    # legged_gym's only_positive_rewards: the per-step sum of every term but
    # termination is clipped at zero, so ending an episode early never pays.
    only_positive: bool = True


# termination is applied once, when the robot falls (not per second).
_REGULARIZE = dict(lin_vel_z=-2.0, ang_vel_xy=-0.05, orientation=-1.0, torques=-2e-4,
                   dof_acc=-2.5e-7, action_rate=-0.01, termination=-10.0)

TASKS = {
    'walk': Task('walk', 'Track commanded forward, lateral and yaw velocity.',
                 lin_vel_x=(-0.6, 1.0), lin_vel_y=(-0.4, 0.4), ang_vel_z=(-1.0, 1.0),
                 rewards=dict(tracking_lin_vel=1.0, tracking_ang_vel=0.5, feet_air_time=1.0,
                              **_REGULARIZE)),
    # Wheel-legged robots (Go2W) roll rather than step: robot_lab's own Go2W
    # weights (rough_env_cfg.py: track_lin_vel_xy_exp 3.0, track_ang_vel_z_exp
    # 1.5, feet_air_time 0, stand_still -2.0 only without a command).
    'wheeled_walk': Task('wheeled_walk', 'Track commanded velocity on wheels; hold the pose when the command is zero.',
                         lin_vel_x=(-0.6, 1.0), lin_vel_y=(-0.4, 0.4), ang_vel_z=(-1.0, 1.0),
                         rewards=dict(tracking_lin_vel=3.0, tracking_ang_vel=1.5, stand_still_without_cmd=-2.0,
                                      **dict(_REGULARIZE, torques=-2.5e-5))),
    # Upstream BHL velocity task (HybridRobotics/berkeley-humanoid-lite,
    # tasks/locomotion/velocity/config/humanoid/env_cfg.py RewardsCfg/CommandsCfg).
    'humanoid_walk': Task('humanoid_walk', 'Biped velocity tracking with single-stance stepping (BHL upstream weights).',
                          lin_vel_x=(-1.0, 1.0), lin_vel_y=(-0.5, 0.5), ang_vel_z=(-1.5, 1.5),
                          rewards=dict(tracking_lin_vel=2.0, tracking_ang_vel=1.0, termination=-10.0,
                                       lin_vel_z=-0.1, ang_vel_xy=-0.05, orientation=-1.0, action_rate=-0.001,
                                       torques=-2e-5, dof_acc=-1e-7, feet_air_time_biped=2.0, feet_slide=-0.1,
                                       joint_deviation=-1.0)),
    'turn_in_place': Task('turn_in_place', 'Turn on the spot at the commanded yaw rate.',
                          ang_vel_z=(-1.0, 1.0), min_ang_vel_z=0.3,
                          rewards=dict(tracking_ang_vel=1.5, hold_position=-1.0, feet_air_time=0.5,
                                       **_REGULARIZE)),
    'stand': Task('stand', 'Stand still and upright in the default pose.',
                  rewards=dict(alive=1.0, stand_still=-1.0, hold_position=-1.0, base_height=-20.0,
                               **_REGULARIZE)),
    'push_recovery': Task('push_recovery', 'Stand, and recover from random pushes.',
                          push_interval_s=4.0, push_velocity=0.6,
                          rewards=dict(alive=1.0, stand_still=-0.5, hold_position=-0.5, base_height=-20.0,
                                       **_REGULARIZE)),
    # Rewards are staged: uprightness always, height once roughly upright, pose once standing.
    # get_up plus roll_over shaping (upright_rate): the first get_up policy never
    # rolled back from poses tilted past 90 degrees (2026-11-14 evidence).
    'get_up_roll': Task('get_up_roll', 'Get up from a collapsed pose; rolling towards upright is rewarded as it happens.',
                        reset='fallen', terminate_on_fall=False, only_positive=False, resample_s=1e9,
                        rewards=dict(upright=2.0, roll_over=2.0, standing_height=2.0, upright_pose=-0.5,
                                     ang_vel_xy=-0.05, torques=-2e-4, dof_acc=-2.5e-7, action_rate=-0.01)),
    'get_up': Task('get_up', 'Get up from a collapsed pose and stand in the default pose.',
                   reset='fallen', terminate_on_fall=False, only_positive=False, resample_s=1e9,
                   rewards=dict(upright=2.0, standing_height=2.0, upright_pose=-0.5, ang_vel_xy=-0.05,
                                torques=-2e-4, dof_acc=-2.5e-7, action_rate=-0.01)),
}

FALLEN_POOL = 256                  # settled collapsed states drawn by get_up resets
FALLEN_SETTLE_S = 1.5
STAIR_TREAD_M = .3
GAIT_SWING = .45                   # unitree_rl_gym's G1: stance for 0.55 of the cycle
STAIR_MAX_RISE_M = .18
STAIR_STEPS = 10


@dataclass
class Randomization:
    """Per-episode physics variation (legged_gym's domain randomisation)."""
    friction: tuple = (0.5, 1.25)          # floor and robot geoms (MuJoCo takes the larger)
    added_mass_kg: tuple = (-1.0, 2.0)     # on the floating base body
    motor_strength: tuple = (0.9, 1.1)     # scales the PD actuators' kp and kd
    variants: int = 16                     # model copies; each episode draws one


# legged_gym's noise_scales, multiplied by the contract's observation scales.
OBS_NOISE = dict(ang_vel=0.2, gravity_vec=0.05, dof_pos=0.01, dof_vel=1.5, height_scan=0.1)

# Isaac Lab's Spot task (isaac-sim/IsaacLab v2.1.0, config/spot, BSD-3-Clause) pays
# for stepping in a trot at any commanded speed. Speed tracking alone hardly misses
# a slow command, so without these terms standing still is a local optimum.
SPOT_GAIT_REWARDS = dict(stepping=5.0, trot=10.0)
SPOT_MODE_TIME_S = 0.3         # longest swing or stance that pays while moving
SPOT_GAIT_STD = 0.1
SPOT_GAIT_MAX_ERROR_S = 0.2
SPOT_BODY_SPEED = 0.5          # a faster body counts as moving without a command
# The gait terms alone taught the B2 to stamp (2027-01-01). Walk These Ways'
# feet_impact_vel (Improbable-AI/walk-these-ways, MIT) charges for it: the squared
# downward speed a foot had one step before it touches the ground.

STICKING_IMPRATIO = 10.0       # robot_lab_mujoco.mujoco_spawner.GRASP_IMPRATIO

TERRAIN_HALF_SIZE_M = 25.0
TERRAIN_RESOLUTION_M = 0.1
TERRAIN_FLAT_RADIUS_M = 1.0
# On stairs, this share of episodes starts standing in front of a riser,
# facing up: trained policies froze when a front foot met a riser from a
# standstill, which spawning on the flat pad never produced (2026-11-18).
RISER_START_FRACTION = 0.3
RISER_START_BACK_M = 0.3      # base this far before the riser
# Hills as in the generated worlds (min_wavelength_m 4). Starting only on the flat
# pad would leave turns on the spot and slow commands without any slope.
SLOPE_MIN_WAVELENGTH_M = 4.0
SLOPE_MAX_WAVELENGTH_M = 12.0
SLOPE_HALF_RELIEF_M = 4.0
SLOPE_START_FRACTION = 0.8    # the rest start on the flat pad
SLOPE_START_MARGIN_M = 6.0    # from the edge of the heightfield


def rough_terrain_heights(seed, roughness=0.03, half_size=TERRAIN_HALF_SIZE_M,
                          resolution=TERRAIN_RESOLUTION_M, flat_radius=TERRAIN_FLAT_RADIUS_M):
    """Square grid of heights (m): smoothed noise within +-roughness, flat (0) near the origin."""
    rng = np.random.default_rng(seed)
    cells = int(round(2 * half_size / resolution)) + 1
    heights = np.zeros((cells, cells))
    # Bumps at 0.3-1.2 m wavelengths (bilinear upsampling of coarse noise).
    for wavelength, weight in ((1.2, 0.6), (0.6, 0.3), (0.3, 0.1)):
        coarse = int(np.ceil(2 * half_size / wavelength)) + 2
        noise = rng.uniform(-1.0, 1.0, (coarse, coarse))
        axis = np.linspace(0, coarse - 1.001, cells)
        i0, f = np.floor(axis).astype(int), axis - np.floor(axis)
        rows = noise[i0] * (1 - f)[:, None] + noise[i0 + 1] * f[:, None]
        heights += weight * (rows[:, i0] * (1 - f)[None, :] + rows[:, i0 + 1] * f[None, :])
    heights *= roughness / max(1e-9, np.abs(heights).max())
    axis = np.linspace(-half_size, half_size, cells)
    radius = np.hypot(axis[:, None], axis[None, :])
    heights *= np.clip((radius - flat_radius) / flat_radius, 0.0, 1.0)
    return heights


def stairs_terrain_heights(rise, tread=STAIR_TREAD_M, half_size=TERRAIN_HALF_SIZE_M,
                           resolution=TERRAIN_RESOLUTION_M, flat_radius=TERRAIN_FLAT_RADIUS_M, steps=STAIR_STEPS):
    """Pyramid stairs (square rings) climbing ``steps`` from a flat spawn, then descending."""
    cells = int(round(2 * half_size / resolution)) + 1
    axis = np.linspace(-half_size, half_size, cells)
    ring = np.maximum(np.abs(axis)[:, None], np.abs(axis)[None, :])
    index = np.floor(np.maximum(0., ring - flat_radius) / tread)
    level = np.minimum(index, steps) - np.maximum(0., index - steps)
    return rise * np.maximum(0., level)


def slopes_terrain_heights(seed, slope_deg=25.0, half_size=TERRAIN_HALF_SIZE_M, resolution=TERRAIN_RESOLUTION_M,
                           flat_radius=TERRAIN_FLAT_RADIUS_M):
    """Smooth hills whose steepest grade is ``slope_deg``, flat (0) near the origin."""
    cells = int(round(2 * half_size / resolution)) + 1
    frequency = np.hypot(np.fft.fftfreq(cells, resolution)[:, None], np.fft.rfftfreq(cells, resolution)[None, :])
    band = (frequency >= 1 / SLOPE_MAX_WAVELENGTH_M) & (frequency <= 1 / SLOPE_MIN_WAVELENGTH_M)
    spectrum = np.fft.rfft2(np.random.default_rng(seed).standard_normal((cells, cells)))
    # Amplitude ~ wavelength: every wavelength adds the same grade.
    heights = np.fft.irfft2(spectrum * band / np.maximum(frequency, 1e-9), s=(cells, cells))
    heights -= heights[cells // 2, cells // 2]
    axis = np.linspace(-half_size, half_size, cells)
    ramp = np.clip((np.hypot(axis[:, None], axis[None, :]) - flat_radius) / SLOPE_MIN_WAVELENGTH_M, 0.0, 1.0)
    heights *= ramp * ramp * (3 - 2 * ramp)
    heights *= math.tan(math.radians(slope_deg)) / np.hypot(*np.gradient(heights, resolution)).max()
    return heights * min(1.0, SLOPE_HALF_RELIEF_M / np.abs(heights).max())


def _package_map(urdf):
    from ament_index_python.packages import get_package_share_directory
    names = set(re.findall(r"package://([^/]+)/", urdf)) | set(re.findall(r"\$\(find\s+([^)]+)\)", urdf))
    result = {}
    for name in names:
        try:
            result[name] = get_package_share_directory(name)
        except Exception:  # noqa: BLE001 - unresolved packages stay as written
            pass
    return result


def template_directory(robot):
    """The provisioned rl_sar policy directory a robot trains in the contract of."""
    from ament_index_python.packages import get_package_share_directory
    name = TRAINABLE.get(robot)
    if not name:
        raise ValueError('%s has no trainable template policy (trainable: %s)'
                         % (robot, ', '.join(sorted(TRAINABLE))))
    if name == 'bhl_policy_humanoid':
        from .bhl_training import write_template
        return str(write_template())
    if robot in _TEMPLATES:
        from .legged_templates import write_template as write_robot_template
        return str(write_robot_template(robot))
    return os.path.join(get_package_share_directory('robot_lab_adapter'), 'policies', 'rl_sar', name)


def build_model_xml(robot, contract, armature=0.01, terrain='flat', roughness=0.03):
    """MJCF of *robot* on a floor with the contract's in-step PD actuators.

    ``terrain='rough'`` or ``'slopes'`` replaces the plane by a heightfield whose
    heights the environment writes after compiling (*_terrain_heights).

    The URDF import, mesh staging and PD actuators are the MuJoCo bridge's
    own (robot_lab_mujoco.mujoco_spawner / joint_pd); foot touch sensors are
    added at each leg's lowest collision sphere. A template with a ``native``
    model trains on that MJCF instead (legged_native.native_plant); one with
    ``locked`` joints fixes every joint its policy does not move (locked_urdf).
    """
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from robot_lab_mujoco.joint_pd import JointPDCommand
    from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf, _xacro_to_urdf
    profile = robot_profiles()[robot]
    native = _TEMPLATES.get(robot, {}).get('native')
    if native:
        from .legged_native import native_plant
        mjcf = native_plant(os.path.join(os.path.dirname(profile['native_mjcf']), native['model']), contract,
                            native.get('colliding'))
    else:
        model = os.path.join(get_package_share_directory(profile['package']), profile['xacro'])
        urdf = _xacro_to_urdf(model)
        locked = _TEMPLATES.get(robot, {}).get('locked')
        if locked:
            from .legged_native import locked_urdf
            urdf = locked_urdf(urdf, contract.training_joint_names(), locked['angles'], locked['colliding'])
        # Relative mesh names (the G1's) resolve against the URDF's own directory, as in the bridge.
        mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name=robot, base_dir=os.path.dirname(model))
        if 'fallback_robot' in mjcf:
            raise RuntimeError('MuJoCo could not import %s' % robot)
        mjcf = JointPDCommand(mujoco_pd_config(contract)).add_actuators(mjcf, armature)
    root = ET.fromstring(mjcf)
    option = root.find('option')
    if option is None:
        option = ET.SubElement(root, 'option')
    option.set('timestep', '%g' % contract.dt)
    option.set('integrator', 'implicitfast')
    worldbody = root.find('worldbody')
    if terrain == 'stairs':
        asset = root.find('asset')
        if asset is None:
            asset = ET.SubElement(root, 'asset')
        cells = int(round(2 * TERRAIN_HALF_SIZE_M / TERRAIN_RESOLUTION_M)) + 1
        # Data in [0, 1] spans the highest possible landing above z = 0.
        ET.SubElement(asset, 'hfield', name='training_terrain', nrow=str(cells), ncol=str(cells),
                      size='%g %g %g 0.1' % (TERRAIN_HALF_SIZE_M, TERRAIN_HALF_SIZE_M, STAIR_MAX_RISE_M * STAIR_STEPS))
        ET.SubElement(worldbody, 'geom', name='training_floor', type='hfield', hfield='training_terrain',
                      pos='0 0 0', friction='1 0.005 0.0001')
    elif terrain in ('rough', 'slopes'):
        half_relief = SLOPE_HALF_RELIEF_M if terrain == 'slopes' else roughness
        asset = root.find('asset')
        if asset is None:
            asset = ET.SubElement(root, 'asset')
        cells = int(round(2 * TERRAIN_HALF_SIZE_M / TERRAIN_RESOLUTION_M)) + 1
        # Data in [0, 1] spans 2 * half_relief, centred on z = 0.
        ET.SubElement(asset, 'hfield', name='training_terrain', nrow=str(cells), ncol=str(cells),
                      size='%g %g %g 0.1' % (TERRAIN_HALF_SIZE_M, TERRAIN_HALF_SIZE_M, 2 * half_relief))
        ET.SubElement(worldbody, 'geom', name='training_floor', type='hfield', hfield='training_terrain',
                      pos='0 0 %g' % -half_relief, friction='1 0.005 0.0001')
    elif terrain == 'flat':
        ET.SubElement(worldbody, 'geom', name='training_floor', type='plane', size='100 100 0.1',
                      friction='1 0.005 0.0001')
    else:
        raise ValueError('terrain must be flat, rough, slopes or stairs, not %r' % terrain)
    # A native model's default class may switch contacts off for every geom without a class.
    worldbody.find("geom[@name='training_floor']").attrib.update(contype='1', conaffinity='1')
    return ET.tostring(root, encoding='unicode')


def _feet(model):
    """Feet and their contact regions: [(body, geoms, local centre, radius)].

    Named feet (FOOT_NAME) use all their collision spheres, or their other
    collision geoms when they have none (a wheel mesh).  Otherwise each leaf
    body below the free body contributes its lowest collision sphere.  The
    region is a sphere around the geoms: 1.6 sphere radii, or 1.1 bounding
    radii for other shapes.
    """
    import mujoco
    children = {}
    for body in range(1, model.nbody):
        children.setdefault(int(model.body_parentid[body]), []).append(body)

    def colliding(body):
        return [g for g in range(model.ngeom) if model.geom_bodyid[g] == body
                and (model.geom_contype[g] or model.geom_conaffinity[g])]

    def spheres(geoms):
        return [g for g in geoms if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]

    leaves = [body for body in range(2, model.nbody) if not children.get(body) and colliding(body)]
    named = [body for body in leaves
             if FOOT_NAME.search(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or '')]
    feet = []
    for body in named or leaves:
        geoms = spheres(colliding(body))
        if not named:
            if not geoms:
                continue
            geoms = [min(geoms, key=lambda g: model.geom_pos[g][2])]
        if geoms:
            centre = np.mean([model.geom_pos[g] for g in geoms], axis=0)
            radius = max(np.linalg.norm(model.geom_pos[g] - centre) + 1.6 * model.geom_size[g][0] for g in geoms)
        else:
            geoms = colliding(body)
            centre = np.asarray(model.geom_pos[geoms[0]], dtype=float)
            radius = 1.1 * max(np.linalg.norm(model.geom_pos[g] - centre) + model.geom_rbound[g] for g in geoms)
        feet.append((body, geoms, centre, float(radius)))
    return feet


def trot_pairs(positions):
    """Indices ((front left, rear right), (front right, rear left)) of four foot positions (x ahead, y left)."""
    positions = np.asarray(positions)
    if len(positions) != 4:
        raise ValueError('The trot reward is for robots with four feet, not %d' % len(positions))
    order = np.argsort(positions[:, 0])
    rear, front = (sorted(order[part], key=lambda i: -positions[i, 1]) for part in (slice(0, 2), slice(2, 4)))
    return (int(front[0]), int(rear[1])), (int(front[1]), int(rear[0]))


def stepping_reward(air, contact, moving):
    """Spot's air_time_reward: short swings and stances while moving, all feet down otherwise."""
    longest = np.maximum(air, contact)
    steps = np.where(longest < SPOT_MODE_TIME_S, longest, 0.0)
    stance = np.clip(contact - air, -SPOT_MODE_TIME_S, SPOT_MODE_TIME_S)
    return np.sum(np.where(moving[:, None], steps, stance), axis=1)


def trot_reward(air, contact, pairs, moving):
    """Spot's GaitReward: diagonal feet swing together, the two diagonals alternate."""
    def error(a, b):
        return np.minimum((a - b) ** 2, SPOT_GAIT_MAX_ERROR_S ** 2)

    (a, b), (c, d) = pairs
    total = sum(error(air[:, i], air[:, j]) + error(contact[:, i], contact[:, j]) for i, j in pairs)
    total = total + sum(error(air[:, i], contact[:, j]) + error(contact[:, i], air[:, j])
                        for i, j in ((a, c), (b, d), (a, d), (c, b)))
    return np.exp(-total / SPOT_GAIT_STD) * moving


def add_foot_sensors(xml):
    """Touch sensors on spheres around each foot; returns (xml, foot count)."""
    import mujoco
    model = mujoco.MjModel.from_xml_string(xml)
    feet = _feet(model)
    root = ET.fromstring(xml)
    bodies = {element.get('name'): element for element in root.iter('body')}
    sensor = root.find('sensor')
    if sensor is None:
        sensor = ET.SubElement(root, 'sensor')
    for index, (body, _, centre, radius) in enumerate(feet):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body)
        site = 'training_foot_%d' % index
        ET.SubElement(bodies[name], 'site', name=site, type='sphere',
                      pos='%g %g %g' % tuple(centre), size='%g' % radius)
        ET.SubElement(sensor, 'touch', name=site + '_touch', site=site)
        # In the world frame. A velocimeter reports along the tilted shin, which hides a foot that swings down.
        ET.SubElement(sensor, 'framelinvel', name=site + '_velocity', objtype='site', objname=site)
    return ET.tostring(root, encoding='unicode'), len(feet)


def upright_rate(ang_vel, gravity):
    """Rate at which body-frame gravity turns towards -z: -d(g_z)/dt.

    With body angular velocity w, body-frame gravity changes as dg/dt = -w x g,
    so -dg_z/dt = w_x g_y - w_y g_x.  As a reward it is potential-based
    shaping of uprightness: its integral is the net change of -g_z, so rolling
    over pays at once while rocking back and forth earns nothing.
    """
    return ang_vel[:, 0] * gravity[:, 1] - ang_vel[:, 1] * gravity[:, 0]


def _quat_rotate_inverse(quaternion, vectors):
    """Rotate (N, 3) world vectors into the bodies given (N, 4) w, x, y, z quaternions."""
    w = quaternion[:, :1]
    q = quaternion[:, 1:]
    a = vectors * (2.0 * w * w - 1.0)
    b = np.cross(q, vectors) * w * 2.0
    c = q * np.sum(q * vectors, axis=1, keepdims=True) * 2.0
    return a - b + c


class LeggedTrainingEnv:
    """Batched MuJoCo environment: ``reset() -> obs``, ``step(actions) -> obs, reward, done, info``."""

    def __init__(self, robot, task='walk', num_envs=256, seed=0, threads=None, episode_s=20.0,
                 model_xml=None, randomization: Optional[Randomization] = None, terrain='flat',
                 roughness=0.03, obs_noise=0.0, latency_s=0.0, height_scan=False,
                 riser_start=RISER_START_FRACTION, slope_deg=25.0, physics='mujoco', sticking_contacts=False, history=1):
        import mujoco
        self.mujoco = mujoco
        self.robot = robot
        self.task = TASKS[task]
        # A template from a published configuration brings that configuration's
        # reward weights for the walk tasks (legged_gym ANYmal: its 30 kg robot
        # would otherwise drown in the Go2-sized torque penalty, 2026-11-18).
        template = _TEMPLATES.get(robot) or dict(walk_rewards=WALK_REWARDS.get(robot, {}),
                                                 walk_task=WALK_TASKS.get(robot, {}))
        if task == 'walk':
            import dataclasses
            # walk_rewards adjusts the trainer's weights; walk_task replaces whole fields of the task.
            rewards = dict(self.task.rewards, **template.get('walk_rewards', {}))
            self.task = dataclasses.replace(self.task, **dict(dict(rewards=rewards), **template.get('walk_task', {})))
        self.template = template_directory(robot)
        self.contract = PolicyContract.load(self.template)
        self.terrain, self.roughness, self.obs_noise = terrain, float(roughness), float(obs_noise)
        xml = model_xml or build_model_xml(robot, self.contract, terrain=terrain, roughness=roughness)
        xml, self.num_feet = add_foot_sensors(xml)
        self.model_xml = xml
        self.model = mujoco.MjModel.from_xml_string(xml)
        if sticking_contacts:
            # Loaded feet creep down a slope with MuJoCo's default contacts (up to 78 mm/s
            # at 20 degrees); these are the bridge's grasping contacts (2026-12-31).
            self.model.opt.cone = int(mujoco.mjtCone.mjCONE_ELLIPTIC)
            self.model.opt.impratio = STICKING_IMPRATIO
        if terrain != 'flat':
            # MuJoCo's native collision routine pushes feet sideways out of a heightfield's
            # prisms, so they sink in and stay; the older one agrees with a plane (2027-01-01).
            self.model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
        self.num_envs = int(num_envs)
        self.rng = np.random.default_rng(seed)
        self.heights = None
        self.warp = None        # GPU physics, once every model variant exists
        self.slope_deg = float(slope_deg)
        self._relief = (rough_terrain_heights(seed, 1.) if terrain == 'rough' else
                        slopes_terrain_heights(seed, self.slope_deg) if terrain == 'slopes' else None)
        self.terrain_level = 1.
        if terrain != 'flat':
            self._write_terrain([self.model])
        c = self.contract
        self.dt = c.dt * c.decimation
        # Physics substeps of each policy step that still apply the previous targets.
        self.max_latency_substeps = min(c.decimation, int(round(max(0.0, float(latency_s)) / c.dt)))
        self.max_steps = int(round(episode_s / self.dt))
        self.names = c.training_joint_names()
        joint = {name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.names}
        if min(joint.values()) < 0:
            raise ValueError('training joints missing from the model')
        self.qpos_index = np.array([self.model.jnt_qposadr[joint[n]] for n in self.names])
        self.qvel_index = np.array([self.model.jnt_dofadr[joint[n]] for n in self.names])
        actuator = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n + '_pd') for n in self.names]
        if min(actuator) < 0:
            raise ValueError('PD actuators missing')
        self.actuator_index = np.array(actuator)
        # Wheel joints: velocity targets, no default pose (as LeggedPolicy).
        self.wheels = np.zeros(c.num_dofs, dtype=bool)
        self.wheels[list(c.wheel_indices)] = True
        self.state_spec = mujoco.mjtState.mjSTATE_FULLPHYSICS
        self.state_size = mujoco.mj_stateSize(self.model, self.state_spec)
        self.threads = [mujoco.MjData(self.model) for _ in range(threads or max(1, (os.cpu_count() or 2) - 2))]
        self._scratch = mujoco.MjData(self.model)
        # Standing height: base raised until the lowest collision point clears the floor.
        self._scratch.qpos[:] = self.model.qpos0
        self._scratch.qpos[self.qpos_index] = c.default_dof_pos
        mujoco.mj_forward(self.model, self._scratch)
        from robot_lab_mujoco.mujoco_spawner import _geom_bottom_z
        lowest = min(_geom_bottom_z(self.model, self._scratch, g)
                     for g in range(self.model.ngeom)
                     if self.model.geom_bodyid[g] > 0 and (self.model.geom_contype[g] or self.model.geom_conaffinity[g]))
        feet = _feet(self.model)
        foot_bottom = min((_geom_bottom_z(self.model, self._scratch, g) for _, geoms, _, _ in feet for g in geoms),
                          default=lowest)
        # Diagonal pairs of a four-legged robot, for the trot reward.
        self.trot_pairs = (trot_pairs([self._scratch.geom_xpos[geoms].mean(axis=0) for _, geoms, _, _ in feet])
                           if len(feet) == 4 else None)
        # spawn_height places the root frame; stand_height is the standing height
        # of the point base_height() measures.  That point is the root frame,
        # except where the root frame sits at the soles (the BHL sim model): there
        # the root body's centre of mass, so falls and height rewards see the torso.
        self.spawn_height = float(self.model.qpos0[2] - foot_bottom)
        root = int(self.model.jnt_bodyid[0])
        self.height_offset = (np.asarray(self.model.body_ipos[root], dtype=float).copy()
                              if self.spawn_height < 0.1 else np.zeros(3))
        self.stand_height = self.spawn_height + float(self.height_offset[2])
        self.sensor_touch = np.array([self.model.sensor_adr[mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SENSOR, 'training_foot_%d_touch' % i)] for i in range(self.num_feet)])
        self.sensor_foot_velocity = np.array([self.model.sensor_adr[mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SENSOR, 'training_foot_%d_velocity' % i)] + np.arange(3)
            for i in range(self.num_feet)]).reshape(self.num_feet, 3)
        # Joints whose deviation from the default pose humanoid_walk penalises
        # (upstream BHL joint_deviation_* terms: hip yaw/roll, ankle roll, arms).
        self.deviation_joints = np.array([bool(DEVIATION_JOINT.search(name))
                                          for name in c.training_joint_names()])
        self.arm_joints, self.trunk_joints = (np.array([bool(pattern.search(name)) for name in c.training_joint_names()])
                                              for pattern in (ARM_JOINT, TRUNK_JOINT))
        # Terrain heights around the base (legged_gym's height measurements),
        # appended after the blind terms so a blind policy can be widened.
        self.height_scan = bool(height_scan)
        self.riser_start = float(riser_start)
        self.scan_points = len(height_scan_points()) if self.height_scan else 0
        self.frame_dim = 3 + 3 + 3 + 3 * c.num_dofs + self.scan_points + (4 if self.task.gait_hz else 0)
        # The policy observes the last `history` observations, newest first, so a policy that
        # observes one can be widened. A new episode starts with its first one repeated.
        self.history = int(history)
        if self.history < 1 or (self.history > 1 and self.height_scan):
            raise ValueError('history must be at least 1, and 1 with a height scan')
        self.obs_dim = self.frame_dim * self.history
        if self.task.gait_hz and self.num_feet != 2:
            raise ValueError('The gait clock is for robots with two feet, not %d' % self.num_feet)
        self.act_dim = c.num_dofs
        n = self.num_envs
        self.state = np.zeros((n, self.state_size))
        self.actions = np.zeros((n, c.num_dofs))
        self.last_actions = np.zeros((n, c.num_dofs))
        self.last_dof_vel = np.zeros((n, c.num_dofs))
        self.commands = np.zeros((n, 3))
        self.latency = np.zeros(n, dtype=np.int64)
        self.last_targets = np.tile(np.where(self.wheels, 0.0, c.default_dof_pos), (n, 1))
        self.episode_step = np.zeros(n, dtype=np.int64)
        self.frames = np.zeros((n, self.history, self.frame_dim), dtype=np.float32)
        self.first_frame = np.ones(n, dtype=bool)
        self.feet_air = np.zeros((n, self.num_feet))
        self.last_foot_velocity = np.zeros((n, self.num_feet, 3))
        self.feet_contact = np.zeros((n, self.num_feet))
        self.clock = np.zeros(n)
        self.home = np.zeros((n, 2))
        self.episode_return = np.zeros(n)
        # Distance the commands asked for this episode (|commanded xy velocity| x time).
        self.commanded_distance = np.zeros(n)
        self.walked_distance = np.zeros(n)      # path length of the base in xy
        self.term_sums = {name: np.zeros(n) for name in self.task.rewards}
        self.randomization = randomization
        self.models = [self.model]
        self.variant = np.zeros(n, dtype=np.int64)
        if randomization is not None:
            self.models = [self._variant_model(randomization) for _ in range(max(1, int(randomization.variants)))]
        if physics == 'warp':
            from .legged_warp import WarpRollout
            self.warp = WarpRollout(self.models, n, c.decimation)
            self.variant = np.arange(n) % len(self.models)
        elif physics != 'mujoco':
            raise ValueError("physics must be 'mujoco' or 'warp', not %r" % (physics,))
        self.reset_all()

    def set_rewards(self, rewards):
        """Use these reward weights from now on, in place of the task's."""
        self.task = replace(self.task, rewards=dict(rewards))
        self.term_sums = {name: np.zeros(self.num_envs) for name in rewards}

    def _variant_model(self, r):
        """A copy of the model with drawn friction, base mass and motor strength."""
        import copy
        mujoco, model = self.mujoco, copy.deepcopy(self.model)
        friction = self.rng.uniform(*r.friction)
        colliding = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        model.geom_friction[colliding, 0] = friction
        base = int(model.jnt_bodyid[list(model.jnt_type).index(mujoco.mjtJoint.mjJNT_FREE)])
        model.body_mass[base] = max(0.1, model.body_mass[base] + self.rng.uniform(*r.added_mass_kg))
        strength = self.rng.uniform(*r.motor_strength)
        model.actuator_gainprm[self.actuator_index, 0] *= strength
        model.actuator_biasprm[self.actuator_index, 1:3] *= strength
        mujoco.mj_setConst(model, mujoco.MjData(model))
        return model

    def _write_terrain(self, models):
        """Heights for the current level into each model's heightfield (rows along y)."""
        if self.terrain == 'rough':
            self.heights = self._relief * self.roughness * self.terrain_level
            data = (self.heights.T + self.roughness) / (2 * self.roughness)
        elif self.terrain == 'slopes':
            self.heights = self._relief * self.terrain_level
            data = (self.heights.T + SLOPE_HALF_RELIEF_M) / (2 * SLOPE_HALF_RELIEF_M)
        else:
            rise = .02 + self.terrain_level * (STAIR_MAX_RISE_M - .02)
            self.heights = stairs_terrain_heights(rise)
            data = self.heights.T / (STAIR_MAX_RISE_M * STAIR_STEPS)
        for model in models:
            model.hfield_data[:] = data.ravel()
        if self.warp is not None:
            self.warp.set_heightfield(data)

    def set_terrain_level(self, level):
        """Curriculum level 0–1; returns the stair rise or relief (m), or the steepest slope (deg)."""
        if self.terrain == 'flat':
            return 0.
        self.terrain_level = float(min(1., max(0., level)))
        self._write_terrain(self.models)
        if self.terrain == 'slopes':
            return math.degrees(math.atan(self.terrain_level * math.tan(math.radians(self.slope_deg))))
        return (.02 + self.terrain_level * (STAIR_MAX_RISE_M - .02) if self.terrain == 'stairs'
                else self.roughness * self.terrain_level)

    def terrain_height(self, xy):
        """Floor height (m) under (N, 2) world points."""
        if self.heights is None:
            return np.zeros(len(xy))
        cells = self.heights.shape[0]
        index = np.clip(np.rint((np.asarray(xy) + TERRAIN_HALF_SIZE_M) / TERRAIN_RESOLUTION_M).astype(int),
                        0, cells - 1)
        return self.heights[index[:, 0], index[:, 1]]

    def terrain_normal(self, xy):
        """Unit floor normals under (N, 2) world points."""
        step = np.eye(2) * 2 * TERRAIN_RESOLUTION_M
        slope = [(self.terrain_height(xy + s) - self.terrain_height(xy - s)) / (4 * TERRAIN_RESOLUTION_M) for s in step]
        normal = np.stack([-slope[0], -slope[1], np.ones(len(xy))], axis=1)
        return normal / np.linalg.norm(normal, axis=1, keepdims=True)

    # --- state -------------------------------------------------------------
    def _fallen_pool(self):
        """Collapsed states: random roll/pitch and joints, dropped and settled with limp PD."""
        from mujoco import rollout
        mujoco, model, data, c = self.mujoco, self.model, self._scratch, self.contract
        lower = model.jnt_range[[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in self.names]]
        starts = np.zeros((FALLEN_POOL, self.state_size))
        targets = np.zeros((FALLEN_POOL, model.nu))
        for i in range(FALLEN_POOL):
            mujoco.mj_resetData(model, data)
            roll = self.rng.choice([self.rng.uniform(-math.pi, math.pi), math.pi / 2 * self.rng.choice([-1, 1]),
                                    math.pi])
            pitch, yaw = self.rng.uniform(-.6, .6), self.rng.uniform(-math.pi, math.pi)
            from scipy.spatial.transform import Rotation
            q = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
            data.qpos[0:3] = (0.0, 0.0, self.stand_height * .8 - self.height_offset[2])
            data.qpos[3:7] = (q[3], q[0], q[1], q[2])
            span = np.where(lower[:, 1] > lower[:, 0], lower[:, 1] - lower[:, 0], 1.)
            joints = c.default_dof_pos + self.rng.uniform(-.35, .35, c.num_dofs) * span
            joints = np.where(lower[:, 1] > lower[:, 0], np.clip(joints, lower[:, 0], lower[:, 1]), joints)
            data.qpos[self.qpos_index] = np.where(self.wheels, 0.0, joints)
            mujoco.mj_forward(model, data)
            mujoco.mj_getState(model, data, starts[i], self.state_spec)
            targets[i, self.actuator_index] = np.where(self.wheels, 0.0, joints)
        steps = int(round(FALLEN_SETTLE_S / c.dt))
        control = np.repeat(targets[:, None, :], steps, axis=1)
        states, _ = rollout.rollout(model, self.threads, starts, control, persistent_pool=True)
        return states[:, -1, :].copy()

    def _reset_state(self, count):
        """Full physics states for *count* fresh episodes (default pose, small noise)."""
        if self.task.reset == 'fallen':
            if getattr(self, '_fallen', None) is None:
                self._fallen = self._fallen_pool()
            return self._fallen[self.rng.integers(len(self._fallen), size=count)].copy()
        mujoco, model, data = self.mujoco, self.model, self._scratch
        c = self.contract
        states = np.zeros((count, self.state_size))
        for i in range(count):
            mujoco.mj_resetData(model, data)
            yaw = self.rng.uniform(-math.pi, math.pi)
            data.qpos[0:3] = (0.0, 0.0, self.spawn_height + 0.02)
            if self.terrain == 'stairs' and self.rng.random() < self.riser_start:
                # Before riser k on one of the four sides of the square pyramid.
                k = int(self.rng.integers(0, STAIR_STEPS))
                side = int(self.rng.integers(4)) * math.pi / 2
                along = TERRAIN_FLAT_RADIUS_M + k * STAIR_TREAD_M - RISER_START_BACK_M
                across = self.rng.uniform(-0.5, 0.5) * along
                x = math.cos(side) * along - math.sin(side) * across
                y = math.sin(side) * along + math.cos(side) * across
                ground = float(self.terrain_height(np.array([[x, y]]))[0])
                yaw = side + self.rng.uniform(-0.2, 0.2)
                data.qpos[0:3] = (x, y, ground + self.spawn_height + 0.02)
            data.qpos[3:7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
            if self.terrain == 'slopes' and self.rng.random() < SLOPE_START_FRACTION:
                # Anywhere on the hills, standing square to the ground.
                reach = TERRAIN_HALF_SIZE_M - SLOPE_START_MARGIN_M
                xy = self.rng.uniform(-reach, reach, (1, 2))
                normal = self.terrain_normal(xy)[0]
                data.qpos[0:3] = (*xy[0], self.terrain_height(xy)[0])
                data.qpos[0:3] += normal * (self.spawn_height + 0.02)
                # Shortest rotation from z to the normal, after the yaw.
                tilt = np.array([1 + normal[2], -normal[1], normal[0], 0.0])
                mujoco.mju_mulQuat(data.qpos[3:7], tilt / np.linalg.norm(tilt), data.qpos[3:7].copy())
            data.qpos[self.qpos_index] = c.default_dof_pos + self.rng.uniform(-0.1, 0.1, c.num_dofs)
            data.qvel[0:6] = self.rng.uniform(-0.2, 0.2, 6)
            data.ctrl[self.actuator_index] = np.where(self.wheels, 0.0, c.default_dof_pos)
            mujoco.mj_forward(model, data)
            mujoco.mj_getState(model, data, states[i], self.state_spec)
        return states

    def base_height(self, qpos):
        """Height above the terrain of the measured base point (see stand_height)."""
        height = qpos[:, 2] - self.terrain_height(qpos[:, 0:2])
        if not np.any(self.height_offset):
            return height
        w, x, y, z = qpos[:, 3], qpos[:, 4], qpos[:, 5], qpos[:, 6]
        ox, oy, oz = self.height_offset
        return height + 2 * (x * z - w * y) * ox + 2 * (y * z + w * x) * oy + (1 - 2 * (x * x + y * y)) * oz

    def _split(self, states):
        """qpos, qvel, ctrl columns of full physics states."""
        nq, nv = self.model.nq, self.model.nv
        qpos = states[:, 1:1 + nq]
        qvel = states[:, 1 + nq:1 + nq + nv]
        return qpos, qvel

    def _sample_commands(self, index):
        task, k = self.task, len(index)
        if not k:
            return
        commands = np.stack([self.rng.uniform(*task.lin_vel_x, k), self.rng.uniform(*task.lin_vel_y, k),
                             self.rng.uniform(*task.ang_vel_z, k)], axis=1)
        if task.min_ang_vel_z > 0:
            sign = np.where(self.rng.random(k) < 0.5, -1.0, 1.0)
            commands[:, 2] = sign * np.maximum(np.abs(commands[:, 2]), task.min_ang_vel_z)
        elif task.name == 'walk':
            if task.slow_share > 0:
                slow = self.rng.random(k) < task.slow_share
                commands[slow] *= self.rng.uniform(.15, .5, (int(slow.sum()), 1))
            if task.single_axis > 0:
                keep = np.eye(3, dtype=bool)[self.rng.integers(3, size=k)]
                commands[(self.rng.random(k) < task.single_axis)[:, None] & ~keep] = 0.0
            # A share of standing commands keeps the policy able to stop.
            commands[self.rng.random(k) < 0.1] = 0.0
        self.commands[index] = commands

    def reset_all(self):
        index = np.arange(self.num_envs)
        self._reset(index)
        return self.observations()

    def _reset(self, index):
        if not len(index):
            return
        self.state[index] = self._reset_state(len(index))
        if len(self.models) > 1 and self.warp is None:
            self.variant[index] = self.rng.integers(len(self.models), size=len(index))
        qpos, _ = self._split(self.state[index])
        self.home[index] = qpos[:, 0:2]
        self.actions[index] = 0.0
        self.last_actions[index] = 0.0
        self.last_dof_vel[index] = 0.0
        self.last_targets[index] = np.where(self.wheels, 0.0, self.contract.default_dof_pos)
        if self.max_latency_substeps:
            self.latency[index] = self.rng.integers(0, self.max_latency_substeps + 1, size=len(index))
        self.episode_step[index] = 0
        self.first_frame[index] = True
        self.feet_air[index] = 0.0
        self.last_foot_velocity[index] = 0.0
        self.feet_contact[index] = 0.0
        if self.task.gait_hz:
            self.clock[index] = self.rng.uniform(0.0, 2 * np.pi, len(index))
        self.episode_return[index] = 0.0
        self.commanded_distance[index] = 0.0
        self.walked_distance[index] = 0.0
        for sums in self.term_sums.values():
            sums[index] = 0.0
        self._sample_commands(index)

    # --- observation --------------------------------------------------------
    def observations(self):
        """The policy's input. With a history, call it once per policy step."""
        c = self.contract
        qpos, qvel = self._split(self.state)
        quat = qpos[:, 3:7]
        gravity = _quat_rotate_inverse(quat, np.tile([0.0, 0.0, -1.0], (self.num_envs, 1)))
        ang_vel = qvel[:, 3:6]       # free-joint angular velocity is in the body frame
        dof_pos = qpos[:, self.qpos_index] - c.default_dof_pos
        dof_pos[:, self.wheels] = 0.0
        dof_vel = qvel[:, self.qvel_index]
        terms = [ang_vel * c.ang_vel_scale, gravity, self.commands * c.commands_scale,
                 dof_pos * c.dof_pos_scale, dof_vel * c.dof_vel_scale, self.actions]
        if self.obs_noise > 0:
            scales = (OBS_NOISE['ang_vel'] * c.ang_vel_scale, OBS_NOISE['gravity_vec'], 0.0,
                      OBS_NOISE['dof_pos'] * c.dof_pos_scale, OBS_NOISE['dof_vel'] * c.dof_vel_scale, 0.0)
            terms = [term + self.obs_noise * scale * self.rng.uniform(-1.0, 1.0, term.shape)
                     for term, scale in zip(terms, scales)]
        if self.height_scan:
            terms.append(self.scan_observation(qpos))
        if self.task.gait_hz:
            terms.append(gait_phase(self.clock, self.commands))
        obs = np.clip(np.concatenate(terms, axis=1), -c.clip_obs, c.clip_obs).astype(np.float32)
        if self.history == 1:
            return obs
        self.frames = np.roll(self.frames, 1, axis=1)
        self.frames[:, 0] = obs
        self.frames[self.first_frame] = obs[self.first_frame, None]
        self.first_frame[:] = False
        return self.frames.reshape(self.num_envs, -1)

    def true_speed(self):
        """The base's linear velocity in its own frame (m/s), which the policy does not observe."""
        qpos, qvel = self._split(self.state)
        return _quat_rotate_inverse(qpos[:, 3:7], qvel[:, 0:3]).astype(np.float32)

    def scan_heights(self, qpos):
        """Base height above the terrain at each scan point, per environment (m)."""
        quat = qpos[:, 3:7]
        yaw = np.arctan2(2 * (quat[:, 0] * quat[:, 3] + quat[:, 1] * quat[:, 2]),
                         1 - 2 * (quat[:, 2] ** 2 + quat[:, 3] ** 2))
        points = height_scan_world(qpos[:, :2], yaw)
        ground = self.terrain_height(points.reshape(-1, 2)).reshape(len(qpos), -1)
        return qpos[:, 2:3] - ground

    def scan_observation(self, qpos):
        """The height_scan term for every environment (HEIGHT_SCAN)."""
        term = height_scan_term(self.scan_heights(qpos))
        if self.obs_noise > 0:
            noise = self.obs_noise * OBS_NOISE['height_scan'] * HEIGHT_SCAN['scale']
            term = term + noise * self.rng.uniform(-1.0, 1.0, term.shape)
        return term

    # --- step ---------------------------------------------------------------
    def step(self, actions):
        from mujoco import rollout
        c, model = self.contract, self.model
        self.last_actions = self.actions
        self.actions = np.clip(np.asarray(actions, dtype=np.float64),
                               c.clip_actions_lower, c.clip_actions_upper)
        control = np.zeros((self.num_envs, c.decimation, model.nu))
        targets = self._targets()
        control[:, :, self.actuator_index] = targets[:, None, :]
        for substep in range(self.max_latency_substeps):
            late = np.flatnonzero(self.latency > substep)
            control[np.ix_(late, [substep], self.actuator_index)] = self.last_targets[late][:, None, :]
        self.last_targets = targets
        if self.task.push_interval_s > 0:
            period = max(1, int(round(self.task.push_interval_s / self.dt)))
            push = (self.episode_step % period == period - 1)
            if np.any(push):
                qpos, qvel = self._split(self.state)
                qvel[push, 0:2] += self.rng.uniform(-1, 1, (int(push.sum()), 2)) * self.task.push_velocity
        if self.warp is not None:
            self.state, sensors = self.warp.step(self.state, control)
        else:
            models = model if len(self.models) == 1 else [self.models[v] for v in self.variant]
            states, sensors = rollout.rollout(models, self.threads, self.state, control,
                                              persistent_pool=True)
            self.state, sensors = states[:, -1, :].copy(), sensors[:, -1, :]
        touch = sensors[:, self.sensor_touch] if self.num_feet else np.zeros((self.num_envs, 0))
        foot_velocity = (sensors[:, self.sensor_foot_velocity] if self.num_feet
                         else np.zeros((self.num_envs, 0, 3)))
        self.episode_step += 1
        self.clock = (self.clock + 2 * np.pi * self.task.gait_hz * self.dt) % (2 * np.pi)
        reward, terms, fallen = self._rewards(touch, foot_velocity)
        timeout = self.episode_step >= self.max_steps
        if self.heights is not None:
            # Leaving the heightfield ends the episode as a time-out, not a fall.
            qpos, _ = self._split(self.state)
            timeout |= np.abs(qpos[:, 0:2]).max(axis=1) > TERRAIN_HALF_SIZE_M - 2.0
        done = (fallen if self.task.terminate_on_fall else np.zeros_like(fallen)) | timeout
        self.episode_return += reward
        self.commanded_distance += np.linalg.norm(self.commands[:, 0:2], axis=1) * self.dt
        qpos_now, qvel_now = self._split(self.state)
        self.walked_distance += np.linalg.norm(qvel_now[:, 0:2], axis=1) * self.dt
        info = dict(terms=terms, fallen=fallen & self.task.terminate_on_fall, timeout=timeout,
                    finished_distance=np.linalg.norm(qpos_now[done, 0:2] - self.home[done], axis=1),
                    finished_commanded_distance=self.commanded_distance[done].copy(),
                    finished_walked_distance=self.walked_distance[done].copy(),
                    upright_fraction=float(np.mean(_quat_rotate_inverse(qpos_now[:, 3:7],
                        np.tile([0.0, 0.0, -1.0], (self.num_envs, 1)))[:, 2] < -.9)),
                    finished_returns=self.episode_return[done].copy(),
                    finished_lengths=self.episode_step[done].copy())
        resample = (self.episode_step % max(1, int(round(self.task.resample_s / self.dt))) == 0) & ~done
        self._sample_commands(np.flatnonzero(resample))
        self._reset(np.flatnonzero(done))
        return self.observations(), reward.astype(np.float32), done, info

    def _rewards(self, touch, foot_velocity=None):
        c, task, dt = self.contract, self.task, self.dt
        qpos, qvel = self._split(self.state)
        quat = qpos[:, 3:7]
        lin_vel = _quat_rotate_inverse(quat, qvel[:, 0:3])
        ang_vel = qvel[:, 3:6]
        gravity = _quat_rotate_inverse(quat, np.tile([0.0, 0.0, -1.0], (self.num_envs, 1)))
        dof_vel = qvel[:, self.qvel_index]
        dof_pos = qpos[:, self.qpos_index]
        torque = self._torques(dof_pos, dof_vel)
        height = self.base_height(qpos)
        fallen = (gravity[:, 2] > -0.5) | (height < 0.4 * self.stand_height)
        cmd = self.commands
        contact = touch > 1.0
        first_contact = (self.feet_air > 0) & contact
        self.feet_air += dt
        moving = np.linalg.norm(cmd[:, :2], axis=1) + np.abs(cmd[:, 2]) > 0.1
        air_time = np.sum((self.feet_air - task.air_time_target_s) * first_contact, axis=1) * moving
        # Isaac Lab's feet_air_time_positive_biped: while exactly one foot is
        # down, the shorter of each foot's current contact/air time, capped.
        self.feet_contact = np.where(contact, self.feet_contact + dt, 0.0)
        in_mode = np.where(contact, self.feet_contact, self.feet_air)
        single = np.sum(contact, axis=1) == 1
        stance = (np.min(np.where(single[:, None], in_mode, 0.0), axis=1) if self.num_feet
                  else np.zeros(self.num_envs))
        biped_air_time = np.minimum(stance, BIPED_AIR_TIME_S) * moving
        self.feet_air[contact] = 0.0
        slide, impact = np.zeros(self.num_envs), np.zeros(self.num_envs)
        if foot_velocity is not None and self.num_feet:
            slide = np.sum(np.linalg.norm(foot_velocity, axis=2) * contact, axis=1)
            impact = np.sum(np.minimum(self.last_foot_velocity[:, :, 2], 0.0) ** 2 * contact, axis=1)
            self.last_foot_velocity = foot_velocity
        # The gait terms also apply to a robot that is pushed or still rolling out.
        in_motion = moving | (np.linalg.norm(lin_vel[:, :2], axis=1) > SPOT_BODY_SPEED)
        gait_contact = np.zeros(self.num_envs)
        if task.gait_hz:
            swing = gait_phase(self.clock, cmd)[:, :2] > np.cos(np.pi * GAIT_SWING)
            gait_contact = np.sum(contact != swing, axis=1)
        values = dict(
            gait_contact=gait_contact,
            stepping=stepping_reward(self.feet_air, self.feet_contact, in_motion),
            trot=(trot_reward(self.feet_air, self.feet_contact, self.trot_pairs, in_motion)
                  if self.trot_pairs else np.zeros(self.num_envs)),
            tracking_lin_vel=np.exp(-np.sum((cmd[:, :2] - lin_vel[:, :2]) ** 2, axis=1) / task.tracking_variance),
            tracking_ang_vel=np.exp(-(cmd[:, 2] - ang_vel[:, 2]) ** 2 / task.tracking_variance),
            lin_vel_z=lin_vel[:, 2] ** 2,
            ang_vel_xy=np.sum(ang_vel[:, :2] ** 2, axis=1),
            orientation=np.sum(gravity[:, :2] ** 2, axis=1),
            torques=np.sum(torque ** 2, axis=1),
            dof_acc=np.sum(((dof_vel - self.last_dof_vel) / dt) ** 2, axis=1),
            action_rate=np.sum((self.actions - self.last_actions) ** 2, axis=1),
            feet_air_time=air_time,
            feet_air_time_biped=biped_air_time,
            feet_slide=slide,
            feet_impact=impact,
            joint_deviation=np.sum(np.abs(dof_pos - c.default_dof_pos)[:, self.deviation_joints], axis=1),
            arm_deviation=np.sum(np.abs(dof_pos - c.default_dof_pos)[:, self.arm_joints], axis=1),
            trunk_deviation=np.sum(np.abs(dof_pos - c.default_dof_pos)[:, self.trunk_joints], axis=1),
            hold_position=np.sum(lin_vel[:, :2] ** 2, axis=1),
            stand_still=np.sum(np.abs(dof_pos - c.default_dof_pos)[:, ~self.wheels], axis=1),
            stand_still_without_cmd=np.sum(np.abs(dof_pos - c.default_dof_pos)[:, ~self.wheels], axis=1) * ~moving,
            base_height=(height - self.stand_height) ** 2,
            alive=np.ones(self.num_envs),
            termination=fallen.astype(np.float64),
            upright=(1. - gravity[:, 2]) / 2. - .5,
            roll_over=upright_rate(ang_vel, gravity),
            standing_height=np.exp(-((height - self.stand_height) / (.25 * self.stand_height)) ** 2) * (gravity[:, 2] < -.7),
            upright_pose=np.sum(np.abs(dof_pos - c.default_dof_pos)[:, ~self.wheels], axis=1) * (gravity[:, 2] < -.9))
        self.last_dof_vel = dof_vel
        reward = np.zeros(self.num_envs)
        terms = {}
        for name, weight in task.rewards.items():
            if name == 'termination':
                continue
            value = weight * values[name] * dt
            reward += value
            self.term_sums[name] += value
            terms[name] = float(np.mean(value))
        if task.only_positive:
            reward = np.maximum(reward, 0.0)
        if 'termination' in task.rewards:
            value = task.rewards['termination'] * values['termination']
            reward += value
            self.term_sums['termination'] += value
            terms['termination'] = float(np.mean(value))
        terms['lin_vel_error'] = float(np.mean(np.linalg.norm(cmd[:, :2] - lin_vel[:, :2], axis=1)))
        terms['ang_vel_error'] = float(np.mean(np.abs(cmd[:, 2] - ang_vel[:, 2])))
        return reward, terms, fallen

    def _targets(self):
        """Leg position targets (default + scaled action), wheel velocity targets (scaled action)."""
        c = self.contract
        scaled = self.actions * c.action_scale
        return np.where(self.wheels, scaled, c.default_dof_pos + scaled)

    def _torques(self, dof_pos, dof_vel):
        c = self.contract
        targets = self._targets()
        torque = np.where(self.wheels, c.rl_kd * (targets - dof_vel),
                          c.rl_kp * (targets - dof_pos) - c.rl_kd * dof_vel)
        return np.clip(torque, -c.torque_limits, c.torque_limits)


def policy_config(contract, robot_key, variant, height_scan=False, gait_hz=0.0, history=1):
    """config.yaml section (rl_sar layout) for a policy trained here."""
    c = contract
    vec = lambda values: [float(v) for v in values]  # noqa: E731
    observations, extra, size = list(OBSERVATIONS), {}, 3 + 3 + 3 + 3 * c.num_dofs
    if height_scan:
        observations, size = observations + ['height_scan'], size + len(height_scan_points())
        extra['height_scan'] = dict(HEIGHT_SCAN)
    if gait_hz:
        observations, size = observations + ['phase'], size + 4
        extra['gait_hz'] = float(gait_hz)
    if history > 1:
        extra['observations_history_fill'] = 'first'
    return {robot_key + '/' + variant: dict(
        model_name='policy.onnx', num_observations=size, observations=observations, **extra, observations_history=list(range(history)) if history > 1 else [],
        observations_history_priority='time', default_commands=[0.0, 0.0, 0.0],
        clip_obs=float(c.clip_obs), clip_actions_lower=vec(c.clip_actions_lower),
        clip_actions_upper=vec(c.clip_actions_upper), rl_kp=vec(c.rl_kp), rl_kd=vec(c.rl_kd),
        num_of_dofs=c.num_dofs, action_scale=vec(c.action_scale), wheel_indices=list(c.wheel_indices),
        lin_vel_scale=float(c.lin_vel_scale), ang_vel_scale=float(c.ang_vel_scale),
        dof_pos_scale=float(c.dof_pos_scale), dof_vel_scale=float(c.dof_vel_scale),
        commands_scale=vec(c.commands_scale), torque_limits=vec(c.torque_limits),
        default_dof_pos=vec(c.default_dof_pos), joint_mapping=list(c.joint_mapping),
        dt=float(c.dt), decimation=int(c.decimation))}
