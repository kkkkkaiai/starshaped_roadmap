#!/usr/bin/env python3
"""Headless navigation runs in the two bundled Gazebo worlds.

Default: the released node (foa_rm) with the start and goal written in star_ros.py, in the Maze.
--trials N: N random start/goal pairs per world, once per method, with the layout of Table I of the paper.
For every run the obstacles are put back and the robot is placed at the start. Results: one JSON per run,
runs.csv and a summary.

Methods: foa_rm = what star_ros.py runs (FOA on the roadmap); foa = FOA without the roadmap;
ours = modulation_nearest_group of star_ros.py in place of the FOA call. The released node does not call
that function: the call is our own guess (docker/star_ros_eval.patch), not the authors' configuration.
"""
import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rospy
from gazebo_msgs.msg import ModelState, ModelStates
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Pose, Twist
from sensor_msgs.msg import LaserScan

NODE_DIR = os.environ.get('SR_NODE_DIR', '/ws/src/starshaped_roadmap/ss_rm')
WORLD_DIR = os.path.join(NODE_DIR, '..', 'env', 'worlds')
# regions (x_min, x_max, y_min, y_max) from the comments in ss_rm/star_ros.py
SCENARIOS = {
    'forest': {'world': 'rectangle_world', 'start': [(-3.6, -2.7, -1.35, 3.2)],
               'goal': [(4.5, 4.8, -1.35, 3.2)]},
    'maze': {'world': 'world1', 'start': [(-3.53, -1.76, 0.372, 1.0)],
             'goal': [(3.9, 4.78, -1.37, 2.0), (1.13, 4.78, -1.37, -0.9)]},
}
PAPER = {('forest', 'foa'): (99.6, 109.9, 20.7), ('forest', 'foa_rm'): (137.0, 108.6, 40.0),
         ('forest', 'ours'): (100, 100, 90.0), ('maze', 'foa_rm'): (115.8, 94.9, 80.0),
         ('maze', 'ours'): (100, 100, 83.3)}
CLEARANCE = 0.30
EXAMPLE = (np.array([-3.2, -0.4]), np.array([4.1, 0.0]))  # start and goal written in ss_rm/star_ros.py


def sample_pairs(scenario, count, seed):
    """Uniform start/goal pairs, at least CLEARANCE away from every obstacle point."""
    config = SCENARIOS[scenario]
    cloud = np.loadtxt(os.path.join(WORLD_DIR, config['world'] + '.pcd'), skiprows=11)[:, :2]
    rng = np.random.default_rng(seed)

    def draw(boxes):
        areas = np.array([(b[1] - b[0]) * (b[3] - b[2]) for b in boxes])
        while True:
            box = boxes[rng.choice(len(boxes), p=areas / areas.sum())]
            point = np.array([rng.uniform(box[0], box[1]), rng.uniform(box[2], box[3])])
            if np.min(np.linalg.norm(cloud - point, axis=1)) >= CLEARANCE:
                return point

    return [(draw(config['start']), draw(config['goal'])) for _ in range(count)]


def obstacle_poses():
    states = rospy.wait_for_message('/gazebo/model_states', ModelStates, timeout=30)
    return {n: p for n, p in zip(states.name, states.pose) if n not in ('turtlebot3', 'ground_plane')}


def largest_shift(before, after):
    return max(np.hypot(after[n].position.x - before[n].position.x,
                        after[n].position.y - before[n].position.y) for n in before)


def set_pose(name, pose):
    state = ModelState()
    state.model_name = name
    state.pose = pose
    rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)(state)


def place_robot(start, layout, cmd_pub):
    """Restore the obstacles and put the robot at the start with yaw 0.

    /gazebo/reset_world is not usable here: it moves the obstacles to the <model> poses of the world
    file, not to the <state> poses that are loaded at launch and shown in the .pcd maps.
    """
    cmd_pub.publish(Twist())
    pose = Pose()
    pose.position.x, pose.position.y = start
    pose.orientation.w = 1.0
    set_pose('turtlebot3', pose)
    for name, obstacle in layout.items():
        set_pose(name, obstacle)
    cmd_pub.publish(Twist())
    rospy.sleep(1.0)
    shift = largest_shift(layout, obstacle_poses())
    if shift > 0.02:
        raise RuntimeError('obstacle layout not restored: %.3f m' % shift)


def run_trial(controller, start, goal, prefix):
    env = dict(os.environ, SR_CONTROLLER=controller, SR_OUTPUT=prefix + '.json', MPLBACKEND='Agg',
               SR_START='%f,%f' % tuple(start), SR_GOAL='%f,%f' % tuple(goal))
    with open(prefix + '.log', 'w') as log:
        try:
            code = subprocess.run([sys.executable, 'star_ros_eval.py'], cwd=NODE_DIR, env=env,
                                  stdout=log, stderr=subprocess.STDOUT, timeout=600).returncode
        except subprocess.TimeoutExpired:
            code = 'wall-clock limit'
    if os.path.exists(prefix + '.json'):
        with open(prefix + '.json') as handle:
            return json.load(handle)
    with open(prefix + '.log') as handle:
        lines = [line for line in handle.read().splitlines() if line.strip()]
    return {'success': False, 'reason': 'crash (%s): %s' % (code, lines[-1][:100] if lines else '')}


def run_scenario(scenario, methods, pairs, output):
    launch = subprocess.Popen(['roslaunch', 'starworlds', 'headless.launch',
                               'world_name:=' + SCENARIOS[scenario]['world']],
                              stdout=open(os.path.join(output, scenario + '_gazebo.log'), 'w'),
                              stderr=subprocess.STDOUT)
    rows = []
    try:
        rospy.wait_for_service('/gazebo/set_model_state', timeout=120)
        rospy.wait_for_message('/scan', LaserScan, timeout=120)
        cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1, latch=False)
        time.sleep(2)
        layout = obstacle_poses()
        for index, (start, goal) in enumerate(pairs):
            for method in methods:
                place_robot(start, layout, cmd_pub)
                prefix = os.path.join(output, '%s_%02d_%s' % (scenario, index, method))
                result = run_trial(method, start, goal, prefix)
                # the node crashes if the first scan arrives before the first odometry message
                retry = None
                if 'NoneType' in result['reason']:
                    place_robot(start, layout, cmd_pub)
                    retry = run_trial(method, start, goal, prefix + '_retry')
                cmd_pub.publish(Twist())
                shift = float(largest_shift(layout, obstacle_poses()))
                row = {'scenario': scenario, 'pair': index, 'method': method,
                       'start': '%.2f %.2f' % tuple(start), 'goal': '%.2f %.2f' % tuple(goal),
                       'obstacle_shift': round(shift, 3)}
                row.update({k: v for k, v in result.items() if k != 'trajectory'})
                row['retry_success'] = retry['success'] if retry else row['success']
                rows.append(row)
                print('[eval] %s pair %02d %-7s success=%d reason=%s time=%.1f s length=%.2f m '
                      'min_range=%.2f m shift=%.3f m' % (
                          scenario, index, method, row['success'], row['reason'],
                          row.get('sim_time', float('nan')), row.get('path_length', float('nan')),
                          row.get('min_range', float('nan')), shift)
                      + (' retry: %s' % retry['reason'] if retry else ''), flush=True)
    finally:
        launch.send_signal(signal.SIGINT)
        launch.wait()
    return rows


def summarize(rows, methods):
    """Print the Table I layout and return {(scenario, method): (TTR, PLR, SR)}."""
    table = {}
    print('\nscenario method   SR %           SR retry  TTR %          PLR %          pairs  contact  ms/step')
    for scenario in SCENARIOS:
        ours = {r['pair']: r for r in rows if r['scenario'] == scenario and r['method'] == 'ours'}
        for method in methods:
            runs = [r for r in rows if r['scenario'] == scenario and r['method'] == method]
            if not runs:
                continue
            rate = 100.0 * sum(r['success'] for r in runs) / len(runs)
            both = [(r, ours[r['pair']]) for r in runs
                    if r['success'] and ours.get(r['pair'], {}).get('success')]
            ttr = 100 * np.mean([a['sim_time'] / b['sim_time'] for a, b in both]) if both else np.nan
            plr = 100 * np.mean([a['path_length'] / b['path_length'] for a, b in both]) if both else np.nan
            steps = [r['compute_ms_mean'] for r in runs if 'compute_ms_mean' in r]
            contact = sum(r['obstacle_shift'] > 0.02 or r.get('min_range', 9) < 0.15 for r in runs)
            table[scenario, method] = (ttr, plr, rate)
            paper = PAPER.get((scenario, method), (np.nan,) * 3)
            print('%-8s %-8s %5.1f (%5.1f)  %7.1f  %5.1f (%5.1f)  %5.1f (%5.1f)  %5d  %7d  %7.2f' % (
                scenario, method, rate, paper[2],
                100.0 * sum(r['retry_success'] for r in runs) / len(runs), ttr, paper[0], plr, paper[1], len(both), contact,
                np.mean(steps) if steps else np.nan))
    print('SR retry: runs that crashed at startup repeated once.')
    print('ours: modulation_nearest_group as called by docker/star_ros_eval.patch, not by the released node.')
    print('In brackets: Table I of the paper. contact: runs with an obstacle moved > 2 cm or a '
          'lidar range < 0.15 m.')
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trials', type=int, default=0,
                        help='random pairs per world; 0 (default): the start and goal written in star_ros.py')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--methods', default='foa_rm')
    parser.add_argument('--forest-only', default='', help='methods to skip in the maze')
    parser.add_argument('--scenarios', help='default: maze without --trials, forest,maze with it')
    parser.add_argument('--output', default=os.environ.get('SR_RESULTS'))
    args = parser.parse_args()
    methods = args.methods.split(',')
    scenarios = (args.scenarios or ('forest,maze' if args.trials else 'maze')).split(',')
    output = args.output or tempfile.mkdtemp(prefix='starshaped_')
    os.makedirs(output, exist_ok=True)

    core = subprocess.Popen(['roscore'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    rows = []
    try:
        time.sleep(3)
        rospy.set_param('/use_sim_time', True)
        rospy.init_node('evaluate', disable_signals=True)
        for scenario in scenarios:
            used = [m for m in methods if scenario == 'forest' or m not in args.forest_only.split(',')]
            pairs = sample_pairs(scenario, args.trials, args.seed) if args.trials else [EXAMPLE]
            rows += run_scenario(scenario, used, pairs, output)
    finally:
        core.send_signal(signal.SIGINT)
        core.wait()

    fields = sorted({key for row in rows for key in row})
    with open(os.path.join(output, 'runs.csv'), 'w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    if not args.trials:
        # a run that crashed at startup is repeated once, and the repeated run counts here
        checks = [('%s, %s: built-in goal reached' % (r['scenario'], r['method']), r['retry_success']) for r in rows]
    else:
        table = summarize(rows, methods)

        if {'ours', 'foa_rm'} <= set(methods) and set(scenarios) == set(SCENARIOS):
            checks = [('ours forest SR >= 80 %', table['forest', 'ours'][2] >= 80),
                      ('ours maze SR >= 73.3 %', table['maze', 'ours'][2] >= 73.3),
                      ('ours SR >= foa_rm SR in both', all(table[s, 'ours'][2] >= table[s, 'foa_rm'][2]
                                                           for s in SCENARIOS)),
                      ('foa_rm TTR > 100 % in both', all(table[s, 'foa_rm'][0] > 100 for s in SCENARIOS))]
        else:
            return 0  # the criterion of the log needs ours and foa_rm in both worlds
    for name, passed in checks:
        print('[demo] %s: %s' % (name, 'yes' if passed else 'NO'))
    passed = all(ok for _, ok in checks)
    print('[demo] RESULT: %s' % ('PASS' if passed else 'FAIL'))
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
