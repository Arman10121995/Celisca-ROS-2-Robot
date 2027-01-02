"""Training templates for legged robots without a provisioned policy (R3.6/R12).

A template is an rl_sar policy directory without a checkpoint (base.yaml,
config.yaml, source.json): the joint order, standing pose, PD gains,
action scale and control period a fresh policy is trained and deployed
in. Each entry comes from a published open-source training configuration
for the same robot, cited in ``source``; nothing here is tuned for
results. Valkyrie has none, so its gains are scaled from another humanoid's.
``write_template`` writes it, as bhl_training does for the
Berkeley Humanoid Lite.
"""
import hashlib
import json
import tempfile
from pathlib import Path

import numpy as np
import yaml

# legged_gym (leggedrobotics/legged_gym, BSD-3-Clause) ANYmal C flat/rough
# configuration: default_joint_angles, control stiffness 80 N m/rad and
# damping 2 N m s/rad on every joint, action_scale 0.5, sim dt 0.005 s with
# decimation 4. Joint names match robot_assets' ANYmal URDF (asset_anymal);
# effort limits are that URDF's own (80 N m). Its flat config's reward
# weights (orientation -5, torques -2.5e-5, feet_air_time 2) replace the
# trainer's Go2-sized walk weights for this robot.
ANYMAL_POSE = {'LF_HAA': 0.0, 'LH_HAA': 0.0, 'RF_HAA': -0.0, 'RH_HAA': -0.0,
               'LF_HFE': 0.4, 'LH_HFE': -0.4, 'RF_HFE': 0.4, 'RH_HFE': -0.4,
               'LF_KFE': -0.8, 'LH_KFE': 0.8, 'RF_KFE': -0.8, 'RH_KFE': 0.8}

# MuJoCo Playground (google-deepmind/mujoco_playground, Apache-2.0) joystick
# configurations of the Barkours and the OP3: standing keyframe, position
# gains, action scale 0.3, 4 ms physics with 50 Hz control, command ranges and
# reward weights. It publishes no checkpoint for these robots. They train on
# their Menagerie MJCF, whose own joint damping adds to the actuator's kd.
# The trainer keeps its own observation layout, squared-torque penalty and
# fall penalty.
PLAYGROUND = 'https://github.com/google-deepmind/mujoco_playground'
BARKOUR_JOINTS = [part + '_' + leg for leg in ('front_left', 'hind_left', 'front_right', 'hind_right')
                  for part in ('abduction', 'hip', 'knee')]
BARKOUR = dict(
    source='MuJoCo Playground barkour/joystick.py; ' + PLAYGROUND, joints=BARKOUR_JOINTS,
    pose={joint: dict(abduction=0.0, hip=0.5, knee=1.0)[joint.split('_')[0]] for joint in BARKOUR_JOINTS},
    action_scale=0.3, effort=18.0, dt=0.004, decimation=5,
    walk_task=dict(lin_vel_x=(-0.6, 1.5), lin_vel_y=(-0.8, 0.8), ang_vel_z=(-0.7, 0.7), air_time_target_s=0.1,
                   rewards=dict(tracking_lin_vel=1.5, tracking_ang_vel=0.8, lin_vel_z=-2.0, ang_vel_xy=-0.05,
                                orientation=-5.0, torques=-2e-4, action_rate=-0.01, stand_still_without_cmd=-0.5,
                                feet_air_time=0.2, termination=-10.0)))
OP3_LEG = dict(hip_yaw=0.0, hip_roll=0.0, hip_pitch=-0.596904, knee=1.13098, ank_pitch=0.534072, ank_roll=0.0)
OP3_ARM = dict(sho_pitch=-0.534072, sho_roll=0.879648, el=-0.62832)
# The right side mirrors the left with opposite signs.
OP3_POSE = {'head_pan': 0.0, 'head_tilt': 0.0,
            **{side + '_' + joint: sign * value + 0.0 for limb in (OP3_ARM, OP3_LEG)
               for side, sign in (('l', 1.0), ('r', -1.0)) for joint, value in limb.items()}}

# No walking configuration of Valkyrie is published. These are Unitree's own for the H1
# (unitreerobotics/unitree_rl_gym, BSD-3-Clause, legged_gym/envs/h1/h1_config.py): standing
# pose, action scale 0.25, 5 ms physics with 50 Hz control, and its gains (N m/rad, N m s/rad)
# times 3, as Valkyrie weighs about 2.8 times as much on legs 5 % longer. Effort limits are
# the Valkyrie URDF's. Yaw and roll of the hip share the H1's hip gains.
VALKYRIE_LEG = dict(HipYaw=(0.0, 150.0, 2.0, 190.0), HipRoll=(0.0, 150.0, 2.0, 350.0),
                    HipPitch=(-0.1, 150.0, 2.0, 350.0), KneePitch=(0.3, 200.0, 4.0, 350.0),
                    AnklePitch=(-0.2, 40.0, 2.0, 205.0), AnkleRoll=(0.0, 40.0, 2.0, 205.0))
VALKYRIE_JOINTS = [side + joint for side in ('left', 'right') for joint in VALKYRIE_LEG]
VALKYRIE_SERVO = [values for _ in ('left', 'right') for values in VALKYRIE_LEG.values()]

TEMPLATES = {
    'asset_anymal': dict(
        name='lab_anymal', robot='anymal',
        source='legged_gym anymal_c config (default_joint_angles, stiffness 80, damping 2, action_scale 0.5, '
               'dt 0.005, decimation 4); https://github.com/leggedrobotics/legged_gym',
        joints=['LF_HAA', 'LF_HFE', 'LF_KFE', 'RF_HAA', 'RF_HFE', 'RF_KFE',
                'LH_HAA', 'LH_HFE', 'LH_KFE', 'RH_HAA', 'RH_HFE', 'RH_KFE'],
        pose=ANYMAL_POSE, kp=80.0, kd=2.0, action_scale=0.5, effort=80.0, dt=0.005, decimation=4,
        # legged_gym AnymalCFlatCfg.rewards.scales over its LeggedRobotCfg defaults. base_height is
        # the lab's: run r2 walked 0.17 m low. At weight -10 that cost 0.3 of the 1.5 for tracking
        # and r3 stayed low, so it is now -40 as for the other four-legged robots.
        walk_rewards=dict(orientation=-5.0, torques=-2.5e-5, feet_air_time=2.0, base_height=-40.0)),
    'menagerie_google_barkour_vb': dict(BARKOUR, name='lab_barkour_vb', robot='barkour_vb', kp=50.0, kd=0.5,
                                        native=dict(model='barkour_vb_mjx.xml')),
    'menagerie_google_barkour_v0': dict(BARKOUR, name='lab_barkour_v0', robot='barkour_v0', kp=35.0, kd=0.65,
                                        native=dict(model='barkour_v0_mjx.xml')),
    'menagerie_robotis_op3': dict(
        name='lab_op3', robot='op3', source='MuJoCo Playground op3/joystick.py; ' + PLAYGROUND,
        # Only the soles collide, as in Playground's op3_mjx_feetonly.xml. Gains are the Menagerie
        # position servo's: kp 21.1 with the damping (1.084) in the joints.
        joints=list(OP3_POSE), pose=OP3_POSE, kp=21.1, kd=0.0,
        action_scale=[0.3 if joint[2:] in OP3_LEG else 0.0 for joint in OP3_POSE], effort=5.0, dt=0.004, decimation=5,
        native=dict(model='op3.xml', colliding='^foot$'),
        # A 3 kg robot: the trainer's default of -1 to 2 kg on the base is not a variation of it.
        randomization=dict(added_mass_kg=(-0.2, 0.3)),
        # Playground's weights with three changes. Its reward has no term for stepping, and with this
        # trainer's far fewer samples the robot only learned to stand, also with single stance paid
        # (op3_walk_r1 to r3); so it gets a gait clock, as Playground's own G1 and T1 have. The
        # commands (-0.6 to 1.5, 0.8 m/s sideways) are narrowed, and only the legs move.
        walk_task=dict(lin_vel_x=(-0.4, 0.8), lin_vel_y=(-0.3, 0.3), ang_vel_z=(-0.7, 0.7), gait_hz=1.5,
                       rewards=dict(tracking_lin_vel=1.5, tracking_ang_vel=0.8, lin_vel_z=-2.0, ang_vel_xy=-0.05,
                                    orientation=-5.0, torques=-2e-4, action_rate=-0.01, stand_still_without_cmd=-0.5,
                                    gait_contact=0.5, feet_slide=-0.1, termination=-10.0))),
    'asset_val_description_valkyrie_sim': dict(
        name='lab_valkyrie', robot='valkyrie',
        source='unitree_rl_gym h1_config.py at 276801e4 with stiffness and damping times 3 (not a Valkyrie '
               'configuration); https://github.com/unitreerobotics/unitree_rl_gym',
        joints=VALKYRIE_JOINTS, pose={joint: servo[0] for joint, servo in zip(VALKYRIE_JOINTS, VALKYRIE_SERVO)},
        kp=[3.0*servo[1] for servo in VALKYRIE_SERVO], kd=[3.0*servo[2] for servo in VALKYRIE_SERVO],
        effort=[servo[3] for servo in VALKYRIE_SERVO], action_scale=0.25, dt=0.005, decimation=4,
        # Only the legs move and only the soles collide; the arms hang at the sides.
        locked=dict(angles=dict(leftShoulderRoll=-1.3, rightShoulderRoll=1.3), colliding='^(left|right)Foot$'),
        randomization=dict(added_mass_kg=(-3.0, 8.0)),
        # The OP3's terms with a slower clock (the H1's is 1.25 Hz). The torque weight is the OP3's
        # over the square of the torques' ratio, near enough zero as in the H1's configuration.
        # base_height is the H1's too.
        walk_task=dict(lin_vel_x=(-0.3, 0.6), lin_vel_y=(-0.2, 0.2), ang_vel_z=(-0.5, 0.5), gait_hz=1.1,
                       rewards=dict(tracking_lin_vel=1.5, tracking_ang_vel=0.8, lin_vel_z=-2.0, ang_vel_xy=-0.05,
                                    orientation=-5.0, torques=-1e-7, action_rate=-0.01, stand_still_without_cmd=-0.5,
                                    gait_contact=0.5, feet_slide=-0.1, base_height=-10.0, termination=-10.0))),
}


def write_template(profile, directory=None):
    """Write the training template of *profile*; returns its directory."""
    spec = TEMPLATES[profile]
    joints = list(spec['joints'])
    n = len(joints)
    digest = hashlib.sha256(json.dumps(spec, sort_keys=True).encode()).hexdigest()
    if directory is None:
        # The leaf is the template's name (recorded as template_policy on export).
        directory = Path(tempfile.gettempdir()) / ('robot_lab_template_%s' % digest[:12]) / spec['name']
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    pose = [float(spec['pose'][j]) for j in joints]
    gains = {key: [float(v) for v in np.broadcast_to(spec[key], n)] for key in ('kp', 'kd', 'effort')}
    (directory / 'base.yaml').write_text(yaml.safe_dump({spec['robot']: dict(
        dt=spec['dt'], decimation=spec['decimation'], num_of_dofs=n, wheel_indices=[],
        fixed_kp=gains['kp'], fixed_kd=gains['kd'], torque_limits=gains['effort'],
        default_dof_pos=pose, joint_names=joints, joint_mapping=list(range(n)))}, sort_keys=False))
    (directory / 'config.yaml').write_text(yaml.safe_dump({spec['robot'] + '/' + spec['name']: dict(
        model_name='', num_observations=9 + 3 * n,
        observations=['ang_vel', 'gravity_vec', 'commands', 'dof_pos', 'dof_vel', 'actions'],
        observations_history=[], observations_history_priority='time', default_commands=[0.0, 0.0, 0.0],
        clip_obs=100.0, clip_actions_lower=[-100.0] * n, clip_actions_upper=[100.0] * n,
        rl_kp=gains['kp'], rl_kd=gains['kd'], num_of_dofs=n,
        action_scale=[float(v) for v in np.broadcast_to(spec['action_scale'], n)],
        wheel_indices=[], lin_vel_scale=2.0, ang_vel_scale=0.25, dof_pos_scale=1.0, dof_vel_scale=0.05,
        commands_scale=[2.0, 2.0, 0.25], torque_limits=gains['effort'], default_dof_pos=pose,
        joint_mapping=list(range(n)), dt=spec['dt'], decimation=spec['decimation'])}, sort_keys=False))
    (directory / 'source.json').write_text(json.dumps(dict(
        robot=spec['robot'], variant=spec['name'], profile=profile, upstream=spec['source'],
        template_sha256=digest, note='training template generated by robot_lab_adapter.legged_templates; no policy'),
        indent=1) + '\n')
    return directory
