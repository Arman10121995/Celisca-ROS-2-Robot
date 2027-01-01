"""How far a G1 moves between entering a goal's tolerance and coming to rest, while it turns to the goal's heading.

python3 turn_drift.py DIR...   (mission reports with their bags beside them; positions are simulator truth)
"""
import glob, json, math, os, sqlite3, sys
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOLERANCE = 0.12
for folder in sys.argv[1:]:
    for report in sorted(glob.glob(folder + '/*g1*_seed?*.json')):
        bags = glob.glob(report + '.tf.bag/*.db3')
        if report.endswith('.trace.json') or not bags:
            continue
        mission = json.load(open(report))
        db = sqlite3.connect(bags[0])
        topics = {n: (i, get_message(t)) for i, n, t in db.execute('select id,name,type from topics')}

        def read(name):
            i, kind = topics[name]
            return [(t * 1e-9, deserialize_message(d, kind)) for t, d in db.execute(
                'select timestamp,data from messages where topic_id=? order by timestamp', (i,))]
        truth = [(t, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in read('/odom/ground_truth')]
        commands = [(t, m.angular.z) for t, m in read('/cmd_vel')]
        line = os.path.basename(report)[:-5].replace('unitree_g1_29dof_', '').replace('generated_', '')
        for step, key in (('resume_a', 'goal_a'), ('near_obstacle_b', 'goal_b')):
            result, goal = mission['steps'].get(step) or {}, mission[key]
            if 'final_truth_xy' not in result:
                continue
            x, y = result['final_truth_xy']
            end = min(range(len(truth)), key=lambda k: math.hypot(truth[k][1] - x, truth[k][2] - y))
            far = max((k for k in range(end) if math.hypot(truth[k][1] - goal['x'], truth[k][2] - goal['y']) > 0.5), default=0)
            enter = next((k for k in range(far, end) if math.hypot(truth[k][1] - goal['x'], truth[k][2] - goal['y'])
                          <= TOLERANCE), None)
            if enter is None:
                line += ' | %s never within %.2f, rest %.2f' % (key[-1], TOLERANCE, result['final_error_truth_m'])
                continue
            a, b = truth[enter], truth[end]
            turn = sum(abs(w) for t, w in commands if a[0] <= t <= b[0]) * 0.05
            line += ' | %s moved %.2f m in %.1f s, commanded turn %.1f rad, rest %.2f' % (
                key[-1], math.hypot(a[1] - b[1], a[2] - b[2]), b[0] - a[0], turn, result['final_error_truth_m'])
        print(line)
