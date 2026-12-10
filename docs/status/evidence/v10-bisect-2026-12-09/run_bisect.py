#!/usr/bin/env python3
"""V10: bisect the Gazebo control round's cross-track rise (October 13 b8e8ba5 -> November 22 b803693) in a separate
test clone (/workspace/molar/bisect/bumperbot_ws; never the main checkout).

Each step: check out the revision in the clone, fill the robot_lab_description/robot_lab_maps git-LFS files from the
main repo, build (under the physics lock), run the November 22 round (6 FollowPath trackers x seeds 11/23/37/41/53,
global a_star_planner, local pure_pursuit, Bumperbot nav_maze, Gazebo) with the clone's own scripts and install, and
pair every trial with October's (compare_rounds.py). A step is 'bad' when the mean paired cross-track change exceeds
THRESHOLD_CM (half of the measured +0.44 cm).

Step 0 re-measures the good end itself: if b8e8ba5 now shows the rise, the cause is outside the code and the bisect
stops. Candidates are the commits touching the run's packages (PATHS). Results: <run>/bisect.json.
"""
import json, os, subprocess, sys
from pathlib import Path

MAIN = Path('/workspace/molar/ros_ws/bumperbot_ws'); CLONE = Path('/workspace/molar/bisect/bumperbot_ws')
RUN = Path('/workspace/molar/robot_lab_runtime/v10-bisect-20261209'); RUN.mkdir(parents=True, exist_ok=True)
OCTOBER = Path('/workspace/molar/robot_lab_runtime/claude-control-cmp')
LOCK = '/workspace/molar/robot_lab_runtime/physics-qualification.lock'
GOOD, BAD = 'b8e8ba5', 'b803693'
THRESHOLD_CM = .22
PATHS = ['src/robot_lab_navigation', 'src/robot_lab_description', 'src/robot_lab_bringup/launch', 'src/robot_lab_bringup/scripts',
         'src/robot_lab_algorithms', 'src/robot_lab_maps/maps/nav_maze', 'scripts/planner_comparison.sh', 'scripts/sim_nav_mission.py',
         'scripts/gazebo_isolation.sh', 'src/robot_lab_robots/config/robots.yaml', 'src/robot_lab_utils']
CONTROLLERS = ['pid_controller', 'lqr_controller', 'mpc_controller', 'nonlinear_mpc', 'feedback_linearization', 'backstepping_controller']
SEEDS = [11, 23, 37, 41, 53]
STATE = RUN/'bisect.json'


def sh(cmd, **kw):
    return subprocess.run(cmd, shell=True, check=True, text=True, capture_output=True, executable='/bin/bash', **kw).stdout


def checkout(rev):
    sh(f'git -C {CLONE} checkout -q -f {rev} && git -C {CLONE} clean -q -fdx -e build -e install -e log')
    for path in sh(f'git -C {MAIN} lfs ls-files -n {rev}').split():
        if path.startswith(('src/robot_lab_description/', 'src/robot_lab_maps/')):
            sh(f'git -C {MAIN} show {rev}:{path} | git -C {MAIN} lfs smudge -- {path} > {CLONE}/{path}')
    (CLONE/'src/ORB_SLAM3/COLCON_IGNORE').touch()


def build(rev, log):
    cmd = (f'flock {LOCK} bash -c "source /opt/ros/humble/setup.bash && cd {CLONE} && '
           f'colcon build --symlink-install --event-handlers console_cohesion+" > {log} 2>&1')
    return subprocess.run(cmd, shell=True, executable='/bin/bash').returncode


def round_(rev):
    out = RUN/rev; out.mkdir(exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID='117', GOALS='3', ROBOT_RADIUS='0.12')
    for seed in SEEDS:
        for controller in CONTROLLERS:
            if (out/f'{controller}_seed{seed}.json').exists():
                continue
            subprocess.run(f'flock -w 3600 {LOCK} {CLONE}/scripts/planner_comparison.sh {out} gazebo bumperbot nav_maze control '
                           f'{controller} {seed} global_planning:=a_star_planner local_planning:=pure_pursuit > /dev/null 2>&1',
                           shell=True, executable='/bin/bash', env=env)
    compare = out/'compare.json'
    subprocess.run(f'source /opt/ros/humble/setup.bash && python3 {MAIN}/docs/status/evidence/v10-control-crosstrack-2026-12-01/compare_rounds.py '
                   f'{OCTOBER} {out} --out {compare} > {out}/compare.txt 2>&1', shell=True, executable='/bin/bash')
    trials = json.loads(compare.read_text())['trials']
    deltas = [t['november']['crosstrack_rms_cm'] - t['october']['crosstrack_rms_cm'] for t in trials.values()
              if t['november'].get('crosstrack_rms_cm') is not None and t['october'].get('crosstrack_rms_cm') is not None]
    return dict(trials=len(deltas), mean_delta_cm=sum(deltas)/max(1, len(deltas)))


def main():
    state = json.loads(STATE.read_text()) if STATE.exists() else dict(steps=[])
    def measure(rev):
        known = next((s for s in state['steps'] if s['revision'] == rev), None)
        if known:
            return known
        full = sh(f'git -C {MAIN} rev-parse {rev}').strip()
        checkout(full)
        code = build(full, RUN/f'build-{full[:8]}.log')
        result = dict(revision=rev, full=full, build_exit=code)
        if code == 0:
            result.update(round_(full[:8]))
            result['bad'] = result['mean_delta_cm'] > THRESHOLD_CM
        state['steps'].append(result); STATE.write_text(json.dumps(state, indent=1)+'\n')
        print(json.dumps(result), flush=True)
        return result
    good = measure(GOOD)
    if good.get('build_exit') or good.get('bad'):
        state['conclusion'] = ('the good end does not build in the clone' if good.get('build_exit') else
                               'the October revision itself now shows the rise: the cause is outside the code')
        STATE.write_text(json.dumps(state, indent=1)+'\n'); print(state['conclusion']); return
    revs = sh(f'git -C {MAIN} rev-list --reverse {GOOD}..{BAD} -- ' + ' '.join(PATHS)).split()
    lo, hi = 0, len(revs)-1                          # revs[hi] (BAD) is known bad; find the first bad
    state['candidates'] = len(revs)
    while lo < hi:
        mid = (lo+hi)//2
        step = measure(revs[mid][:8])
        if step.get('build_exit'):
            # Unbuildable revision: skip it by moving to its neighbour.
            revs.pop(mid); hi -= 1; continue
        if step['bad']:
            hi = mid
        else:
            lo = mid+1
    state['first_bad'] = revs[hi]; STATE.write_text(json.dumps(state, indent=1)+'\n')
    print('first bad', revs[hi], sh(f'git -C {MAIN} log -1 --format=%s {revs[hi]}'))


if __name__ == '__main__':
    main()
