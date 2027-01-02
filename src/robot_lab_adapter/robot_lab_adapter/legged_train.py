#!/usr/bin/env python3
"""Train, export and evaluate legged-robot policies (robot_lab_adapter.legged_training).

  legged-train train --robot unitree_go2 --task walk --envs 512 --iterations 1500 --out RUN
  legged-train export --checkpoint RUN/checkpoints/latest.pt --out RUN/policy
  legged-train evaluate --policy-dir RUN/policy --task walk

``train --randomize --terrain rough --obs-noise 1 --latency-ms 20`` adds
legged_gym-style domain randomisation, a rough heightfield, observation
noise and a per-episode actuation delay (0 to 20 ms).

``train`` writes into RUN: ``run.json`` (settings), ``progress.jsonl`` (one
line per iteration), ``checkpoints/`` and, when it finishes, is interrupted
(SIGINT/SIGTERM) or finds a ``STOP`` file, the deployable policy directory
``policy/``.  Run it with ``legged_policy:=RUN/policy`` on the same robot.
``evaluate`` drives the exported policy through the deployment code
(legged_policy.LeggedPolicy) in the training simulator and reports the
achieved velocities per command.
"""
import argparse
import dataclasses
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np


def _revision():
    try:
        here = Path(__file__).resolve().parent
        return subprocess.run(['git', '-C', str(here), 'rev-parse', '--short', 'HEAD'],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except Exception:  # noqa: BLE001
        return ''


def export_policy(checkpoint, out_dir):
    """Deployable policy directory from a training checkpoint."""
    import torch
    import yaml
    from .legged_policy import PolicyContract
    from .legged_training import policy_config, template_directory
    from .ppo import ActorCritic, export_onnx
    data = torch.load(checkpoint, map_location='cpu', weights_only=False)
    run = data['run']
    template = template_directory(run['robot'])
    contract = PolicyContract.load(template)
    model = ActorCritic(run['obs_dim'], run['act_dim'], tuple(run['hidden']),
                        critic_extra=3 if run.get('critic_velocity') else 0)
    model.load_state_dict(data['model'])
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    source = json.loads((Path(template) / 'source.json').read_text())
    robot_key = source['robot']
    variant = 'lab_' + run['task'] + '_' + run['name']
    shutil.copyfile(Path(template) / 'base.yaml', out / 'base.yaml')
    (out / 'config.yaml').write_text(
        '# Trained by robot_lab_adapter.legged_train in the contract of %s.\n' % Path(template).name
        + yaml.safe_dump(policy_config(contract, robot_key, variant, height_scan=run.get('height_scan', False),
                                       gait_hz=run.get('gait_hz', 0.0), history=run.get('history', 1)),
                         sort_keys=False))
    export_onnx(model, str(out / 'policy.onnx'))
    import hashlib
    onnx_sha256 = hashlib.sha256((out / 'policy.onnx').read_bytes()).hexdigest()
    (out / 'source.json').write_text(json.dumps(dict(
        robot=robot_key, variant=variant, profile=run['robot'],
        # 'upstream'/'revision' are what legged-policy-controller logs.
        upstream='robot_lab_adapter.legged_train', revision=run.get('revision', ''),
        onnx_sha256=onnx_sha256, input_width=int(run['obs_dim']),
        trained_by='robot_lab_adapter.legged_train', template_policy=Path(template).name,
        task=run['task'], iteration=int(data.get('iteration', 0)),
        environment_steps=int(data.get('environment_steps', 0)),
        source_revision=run.get('revision', ''), checkpoint=str(Path(checkpoint).resolve()),
        exported=time.strftime('%Y-%m-%dT%H:%M:%S'),
        qualification='trained in the MuJoCo training environment; runtime evidence pending'),
        indent=1) + '\n')
    # The exported directory must load as an ordinary policy.
    PolicyContract.load(out)
    if run['robot'] == 'berkeley_humanoid_lite_sim':
        # BHL deploys through humanoid_policy_controller (policy_dir:=<out>/bhl).
        from .bhl_training import export_bhl
        export_bhl(model, out / 'bhl', run)
    return out


def train(args):
    import torch
    from .legged_templates import TEMPLATES
    from .legged_training import SPOT_GAIT_REWARDS, LeggedTrainingEnv, Randomization
    from .ppo import PPO
    torch.set_num_threads(args.torch_threads or max(1, (os.cpu_count() or 2) - 2))
    torch.manual_seed(args.seed)
    out = Path(args.out)
    (out / 'checkpoints').mkdir(parents=True, exist_ok=True)
    name = out.name.replace(' ', '_')
    randomization = TEMPLATES.get(args.robot, {}).get('randomization', {})
    env = LeggedTrainingEnv(args.robot, args.task, args.envs, seed=args.seed, threads=args.threads,
                            episode_s=args.episode_s,
                            randomization=Randomization(**randomization) if args.randomize else None,
                            terrain=args.terrain, roughness=args.roughness, obs_noise=args.obs_noise,
                            latency_s=args.latency_ms / 1000.0, height_scan=args.height_scan,
                            riser_start=args.riser_start, slope_deg=args.slope_deg, physics=args.physics,
                            sticking_contacts=args.sticking_contacts, history=args.history)
    tracking = {key: value for key, value in (('tracking_variance', args.tracking_variance),
                                              ('single_axis', args.single_axis),
                                              ('slow_share', args.slow_share)) if value is not None}
    env.task = dataclasses.replace(env.task, **tracking)
    if args.gait_reward:
        if env.trot_pairs is None:
            raise SystemExit('--gait-reward is for robots with four feet')
        rewards = {name: weight for name, weight in env.task.rewards.items() if name != 'feet_air_time'}
        rewards.update({name: args.gait_reward * weight for name, weight in SPOT_GAIT_REWARDS.items()})
        env.set_rewards(rewards)
    if args.soft_landing:
        env.set_rewards(dict(env.task.rewards, feet_impact=-args.soft_landing))
    hidden = (512, 256, 128)
    init_std = args.init_std or (0.3 if args.init_onnx else 1.0)
    init_layers = None
    if args.init_onnx:
        # Warm start from a deployed actor (e.g. the vendored BHL checkpoint):
        # its layer widths, raw observations (identity normaliser) and, for BHL,
        # its commands-first input order.
        from .ppo import read_onnx_mlp
        init_layers = read_onnx_mlp(args.init_onnx)
        hidden = tuple(int(w.shape[0]) for w, _ in init_layers[:-1])
    mirror = None
    if args.mirror_samples or args.mirror_loss:
        from .legged_symmetry import mirror_map
        mirror = mirror_map(env)
    agent = PPO(env.obs_dim, env.act_dim, args.envs, args.steps, device=args.device,
                learning_rate=args.learning_rate, hidden=hidden, entropy=args.entropy, desired_kl=args.desired_kl,
                normalize=init_layers is None, init_std=init_std, mirror=mirror,
                mirror_samples=args.mirror_samples, mirror_loss=args.mirror_loss, quiet_share=args.quiet_share,
                critic_extra=3 if args.critic_velocity else 0, mirror_extra=(1., -1., 1.))
    if init_layers is not None:
        permutation = None
        if args.robot == 'berkeley_humanoid_lite_sim':
            from .bhl_training import input_permutation
            permutation = input_permutation(env.act_dim)
        agent.init_actor(init_layers, permutation, std=init_std)
    run = dict(robot=args.robot, task=args.task, envs=args.envs, steps=args.steps,
               iterations=args.iterations, learning_rate=args.learning_rate, desired_kl=args.desired_kl, entropy=args.entropy, seed=args.seed,
               episode_s=args.episode_s, randomize=bool(args.randomize), terrain=args.terrain,
               roughness=args.roughness, slope_deg=args.slope_deg, obs_noise=args.obs_noise, latency_ms=args.latency_ms, obs_dim=env.obs_dim, act_dim=env.act_dim, hidden=list(hidden),
               height_scan=bool(args.height_scan), riser_start=args.riser_start, sticking_contacts=bool(args.sticking_contacts),
               name=name, revision=_revision(), template=env.template, policy_period_s=env.dt,
               init_onnx=args.init_onnx or None, init_std=init_std,
               rewards=dict(env.task.rewards), tracking_variance=env.task.tracking_variance, single_axis=env.task.single_axis,
               slow_share=env.task.slow_share, gait_hz=env.task.gait_hz,
               mirror_samples=bool(args.mirror_samples), mirror_loss=args.mirror_loss, quiet_share=args.quiet_share,
               history=args.history, critic_velocity=bool(args.critic_velocity),
               gait_reward=args.gait_reward, soft_landing=args.soft_landing, critic_warmup=args.critic_warmup, normalize=init_layers is None,
               stand_height_m=env.stand_height, feet=env.num_feet, started=time.strftime('%Y-%m-%dT%H:%M:%S'),
               device=args.device, torch=str(torch.__version__), physics=args.physics, pid=os.getpid())
    start_iteration, steps_done = 0, 0
    if args.resume:
        # A checkpoint with fewer inputs (no height scan, no history) resumes
        # with zero weights on the new ones: it starts out as the old policy.
        data = agent.load(args.resume, widen=bool(args.height_scan or args.history > 1 or args.critic_velocity),
                          history=args.history)
        start_iteration = int(data.get('iteration', 0))
        steps_done = int(data.get('environment_steps', 0))
        run['resumed_from'] = str(args.resume)
        run['init_std'] = None      # the checkpoint's own
    (out / 'run.json').write_text(json.dumps(run, indent=1) + '\n')
    stop = {'requested': False}

    def request_stop(*_):
        stop['requested'] = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    progress = open(out / 'progress.jsonl', 'a', buffering=1)
    distances, level = [], 0. if args.curriculum else 1.
    if args.curriculum:
        env.set_terrain_level(level)        # before the robots are placed on it
    obs = env.reset_all()
    returns, lengths = [], []
    iteration = start_iteration
    checkpoint = out / 'checkpoints' / 'latest.pt'
    started = time.monotonic()
    # Calculate total iterations for curriculum
    total_iters = args.iterations
    for iteration in range(start_iteration + 1, start_iteration + args.iterations + 1):
        # Curriculum. Rough: relief grows linearly with training progress. Stairs, slopes:
        # legged_gym's terrain curriculum against the commanded distance: raise the
        # rise when robots' paths cover at least 80 % of what their commands asked for,
        # lower it below 40 %. (A fixed 3 m from spawn left the rise at 4.4 cm for
        # 1700 iterations: turning, sideways and slow commands rarely ask for 3 m,
        # 2026-11-18.) Episodes commanding under 1 m (standing, turning) do not count.
        if args.curriculum and args.terrain == 'rough':
            level = (iteration - start_iteration - 1) / max(1, total_iters - 1)
            env.set_terrain_level(level)
        elif args.curriculum and args.terrain in ('stairs', 'slopes') and iteration % 10 == 0 and len(distances) >= 50:
            mean = float(np.mean(distances[-200:]))
            level = min(1., level + .1) if mean > .8 else max(0., level - .05) if mean < .4 else level
            env.set_terrain_level(level)
            distances = []
        tick = time.monotonic()
        sums = {}
        for _ in range(args.steps):
            actions = agent.act(obs, env.true_speed() if args.critic_velocity else None)
            obs, reward, done, info = env.step(actions)
            agent.record(reward, done, info['timeout'] & ~info['fallen'])
            returns.extend(info['finished_returns'].tolist())
            asked = info.get('finished_commanded_distance', np.zeros(0))
            walked = info.get('finished_walked_distance', np.zeros(0))
            distances.extend((walked[asked >= 1.] / asked[asked >= 1.]).tolist())
            lengths.extend((info['finished_lengths'] * env.dt).tolist())
            for key, value in info['terms'].items():
                sums[key] = sums.get(key, 0.0) + value / args.steps
        collected = time.monotonic()
        agent.freeze_actor(iteration - start_iteration <= args.critic_warmup)
        stats = agent.update(obs, env.true_speed() if args.critic_velocity else None)
        steps_done += args.envs * args.steps
        returns, lengths = returns[-200:], lengths[-200:]
        line = dict(iteration=iteration, environment_steps=steps_done,
                    steps_per_s=round(args.envs * args.steps / max(1e-6, collected - tick)),
                    iteration_s=round(time.monotonic() - tick, 3), wall_s=round(time.monotonic() - started, 1),
                    mean_return=float(np.mean(returns)) if returns else None,
                    mean_episode_s=float(np.mean(lengths)) if lengths else None,
                    terms={k: round(v, 6) for k, v in sums.items()}, **{k: round(v, 6) for k, v in stats.items()},
                    terrain_level=round(level, 3) if args.terrain != 'flat' else None)
        if env.warp is not None:
            line.update(warp_overflows=env.warp.overflows, warp_diverged=env.warp.diverged)
        progress.write(json.dumps(line) + '\n')
        if iteration % args.checkpoint_every == 0 or stop['requested'] or (out / 'STOP').exists():
            agent.save(checkpoint, run=run, iteration=iteration, environment_steps=steps_done)
            shutil.copyfile(checkpoint, out / 'checkpoints' / ('model_%05d.pt' % iteration))
        if stop['requested'] or (out / 'STOP').exists():
            break
    agent.save(checkpoint, run=run, iteration=iteration, environment_steps=steps_done)
    policy = export_policy(checkpoint, out / 'policy')
    progress.write(json.dumps(dict(event='finished', iteration=iteration, environment_steps=steps_done,
                                   policy=str(policy), stopped=bool(stop['requested'] or (out / 'STOP').exists()))) + '\n')
    progress.close()
    print(json.dumps(dict(policy=str(policy), iteration=iteration, environment_steps=steps_done)))
    return 0


def evaluate(args):
    """Run the exported policy through the deployment code in the training simulator."""
    from .legged_policy import LeggedPolicy, LeggedState, PolicyContract
    from .legged_training import LeggedTrainingEnv
    directory = Path(args.policy_dir)
    contract = PolicyContract.load(directory)
    robot = contract.source['profile']
    policy = LeggedPolicy(contract, model_path=str(directory / 'policy.onnx'))
    env = LeggedTrainingEnv(robot, args.task, 1, seed=args.seed, threads=1, episode_s=1e9,
                            terrain=args.terrain, roughness=args.roughness, slope_deg=args.slope_deg,
                            height_scan=contract.height_scan is not None, sticking_contacts=args.sticking_contacts)
    commands = [tuple(float(v) for v in item.split(',')) for item in args.commands.split(';') if item.strip()]
    phases = []
    for command in commands:
        env._reset(np.array([0]))
        policy.reset()
        env.commands[0] = command
        steps = int(round(args.seconds / env.dt))
        settle = int(round(1.0 / env.dt))
        measured, fallen = [], False
        for step in range(steps):
            qpos, qvel = env._split(env.state)
            quat = qpos[0, 3:7]
            state = LeggedState(dict(zip(env.names, qpos[0, env.qpos_index])),
                                dict(zip(env.names, qvel[0, env.qvel_index])),
                                quat, qvel[0, 3:6], height_scan=env.scan_heights(qpos)[0] if env.height_scan else None)
            policy.step(state, command)
            _, _, done, info = env.step(policy.actions[None, :])
            if done[0]:
                fallen = bool(info['fallen'][0])
                break
            if step >= settle:
                from .legged_training import _quat_rotate_inverse
                qpos, qvel = env._split(env.state)
                linear = _quat_rotate_inverse(qpos[:, 3:7], qvel[:, 0:3])[0]
                measured.append((linear[0], linear[1], qvel[0, 5]))
        mean = np.mean(measured, axis=0) if measured else [math.nan] * 3
        phase = dict(command=list(command), measured=[round(float(v), 3) for v in mean],
                     seconds=round(len(measured) * env.dt, 2), fallen=fallen)
        if args.task == 'get_up':
            # Where the episode ended: standing means upright within 25 deg and at 80 % of standing height.
            from .legged_training import _quat_rotate_inverse
            qpos, _ = env._split(env.state)
            gravity_z = float(_quat_rotate_inverse(qpos[:, 3:7], np.array([[0., 0., -1.]]))[0, 2])
            ratio = float(env.base_height(qpos[:1])[0] / env.stand_height)
            phase.update(final_gravity_z=round(gravity_z, 3), final_height_ratio=round(ratio, 3),
                         stood=bool(gravity_z < -0.9 and ratio > 0.8))
        phases.append(phase)
    report = dict(policy=str(directory), robot=robot, task=args.task, phases=phases, terrain=args.terrain,
                  **(dict(stood=sum(p['stood'] for p in phases), trials=len(phases)) if args.task == 'get_up' else {}),
                  simulator='mujoco (training environment)', deployment_code='legged_policy.LeggedPolicy')
    print(json.dumps(report, indent=1))
    if args.out:
        Path(args.out).write_text(json.dumps(report, indent=1) + '\n')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    t = sub.add_parser('train')
    t.add_argument('--robot', required=True)
    t.add_argument('--task', default='walk')
    t.add_argument('--envs', type=int, default=512)
    t.add_argument('--iterations', type=int, default=1500)
    t.add_argument('--steps', type=int, default=24, help='policy steps per environment per iteration')
    t.add_argument('--learning-rate', type=float, default=1e-3)
    t.add_argument('--entropy', type=float, default=0.01)
    t.add_argument('--desired-kl', type=float, default=0.01,
                   help='adaptive learning-rate KL target; 0 keeps --learning-rate fixed (gentle warm-start fine-tunes)')
    t.add_argument('--seed', type=int, default=1)
    t.add_argument('--episode-s', type=float, default=20.0)
    t.add_argument('--threads', type=int, default=0, help='MuJoCo rollout threads (0: CPUs - 2)')
    t.add_argument('--torch-threads', type=int, default=0, help='torch threads for the update (0: CPUs - 2)')
    t.add_argument('--device', default='cpu', help='torch device: cuda needs scripts/gpu_torch_env.sh on the Orin')
    t.add_argument('--physics', choices=('mujoco', 'warp'), default='mujoco',
                   help='mujoco: CPU threads; warp: MuJoCo Warp on the GPU, best with 2048 robots or more')
    t.add_argument('--randomize', action='store_true',
                   help='per-episode friction, added base mass and motor strength')
    t.add_argument('--terrain', choices=('flat', 'rough', 'slopes', 'stairs'), default='flat')
    t.add_argument('--roughness', type=float, default=0.03, help='rough terrain height range (+- m)')
    t.add_argument('--slope-deg', type=float, default=25.0, help='steepest grade of the slopes terrain')
    t.add_argument('--curriculum', action='store_true',
                   help='start easy: roughness grows over training; stairs and slopes as the robots keep up')
    t.add_argument('--sticking-contacts', action='store_true',
                   help='feet that do not creep down a slope (elliptic friction cone, impratio 10)')
    t.add_argument('--obs-noise', type=float, default=0.0, help='observation noise level (1: legged_gym)')
    t.add_argument('--latency-ms', type=float, default=0.0,
                   help='largest actuation delay, drawn per episode (at most one policy step)')
    t.add_argument('--checkpoint-every', type=int, default=50)
    t.add_argument('--init-onnx', default='', help='warm-start the actor from this Gemm/Elu ONNX (raw observations)')
    t.add_argument('--init-std', type=float, default=None,
                   help='initial action noise (default 1, or 0.3 with --init-onnx)')
    t.add_argument('--tracking-variance', type=float, default=None,
                   help='tolerance of the velocity tracking rewards (default 0.25; smaller: slow commands count)')
    t.add_argument('--single-axis', type=float, default=None,
                   help='share of walk commands on one axis only: pure turns, sideways or straight (default 0)')
    t.add_argument('--slow-share', type=float, default=None,
                   help='share of walk commands scaled to 15-50 %% of their value (default 0)')
    t.add_argument('--gait-reward', type=float, default=0.0,
                   help="scale of Isaac Lab's Spot gait rewards, in place of feet_air_time: pays a four-legged robot "
                        'for trotting at any commanded speed, against standing still under slow commands (default 0)')
    t.add_argument('--soft-landing', type=float, default=0.0,
                   help='penalty on the squared speed at which feet come down; use it with --gait-reward, which alone '
                        'teaches stamping (default 0)')
    t.add_argument('--mirror-samples', action='store_true',
                   help='learn from the left/right mirror image of the samples as well; needs a policy that is '
                        'nearly symmetric already (mirror_used in progress.jsonl), else use --mirror-loss')
    t.add_argument('--mirror-loss', type=float, default=0.0,
                   help='weight of the squared difference between the policy and its mirror image (default 0)')
    t.add_argument('--quiet-share', type=float, default=0.0,
                   help='share of robots that act with 0.4 times the action noise (default 0)')
    t.add_argument('--critic-warmup', type=int, default=0,
                   help='iterations at the start during which only the critic learns')
    t.add_argument('--height-scan', action='store_true',
                   help="observe terrain heights around the base (legged_gym's height measurements)")
    t.add_argument('--riser-start', type=float, default=0.3,
                   help='share of stairs episodes that start just before a riser')
    t.add_argument('--history', type=int, default=1,
                   help='the policy observes this many of the last observations (default 1)')
    t.add_argument('--critic-velocity', action='store_true',
                   help="the critic also gets the robot's true speed, which the policy never does")
    t.add_argument('--resume', default='')
    t.add_argument('--out', required=True)
    e = sub.add_parser('export')
    e.add_argument('--checkpoint', required=True)
    e.add_argument('--out', required=True)
    v = sub.add_parser('evaluate')
    v.add_argument('--policy-dir', required=True)
    v.add_argument('--task', default='walk')
    v.add_argument('--commands', default='0.5,0,0;0,0,0.8;0,0,0')
    v.add_argument('--seconds', type=float, default=6.0)
    v.add_argument('--seed', type=int, default=3)
    v.add_argument('--terrain', choices=('flat', 'rough', 'slopes', 'stairs'), default='flat')
    v.add_argument('--roughness', type=float, default=0.03)
    v.add_argument('--slope-deg', type=float, default=25.0)
    v.add_argument('--sticking-contacts', action='store_true')
    v.add_argument('--out', default='')
    args = parser.parse_args(argv)
    if args.command == 'train':
        if args.threads <= 0:
            args.threads = None
        return train(args)
    if args.command == 'export':
        print(export_policy(args.checkpoint, args.out))
        return 0
    return evaluate(args)


if __name__ == '__main__':
    sys.exit(main())
