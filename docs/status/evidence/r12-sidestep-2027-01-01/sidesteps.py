"""sidesteps.py DIR...: per mission, how often the robot was commanded sideways and where it then stood from goal B."""
import glob, json, os, sqlite3, sys
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message
for d in sys.argv[1:]:
    for report in sorted(glob.glob(d + '/*_seed?.json')):
        step = json.load(open(report)).get('steps', {}).get('near_obstacle_b') or {}
        t = []
        for db in sorted(glob.glob(report + '.tf.bag/*.db3')):
            rows = sqlite3.connect(db).execute(
                "select timestamp, data from messages where topic_id in "
                "(select id from topics where name = '/cmd_vel') order by timestamp")
            t += [stamp * 1e-9 for stamp, raw in rows if abs(deserialize_message(raw, Twist).linear.y) > 1e-6]
        starts = sum(b - a > 2 for a, b in zip([-1e9] + t, t))
        print('%-58s %4d sideways commands in %d approaches, error at B %s' % (
            os.path.basename(report)[:-5], len(t), starts, step.get('final_error_truth_m')))
