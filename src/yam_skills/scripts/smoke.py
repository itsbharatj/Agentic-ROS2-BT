#!/usr/bin/env python3
"""Skill check with known poses (scripted, no perception).

Per scene: reset, home, then approach / grasp / carry / place_at for each cube. The first cube records the drop, the
others replay it. The table at the end comes from ground truth. Needs cell.launch.py running.
"""
import argparse
import json
import math
import random
import sys

import rclpy
from agentic_bt_interfaces.action import Skill
from agentic_bt_interfaces.srv import GetGroundTruth, ResetScene
from rclpy.action import ActionClient
from rclpy.node import Node

CUBES = ('cube_red', 'cube_green', 'cube_blue', 'cube_yellow')
BOXES = ((0.30, 0.27), (0.38, 0.24), (0.20, 0.32), (0.36, 0.23))
RELEASE_Z = 0.12


def random_scene(seed):
    """Cubes anywhere in the contract region with any yaw; the box takes the listed positions in turn."""
    rng = random.Random(seed)
    spots = []
    while len(spots) < 4:
        p = (rng.uniform(0.24, 0.39), rng.uniform(-0.24, 0.08))
        if all(math.dist(p, q) >= 0.09 for q in spots):
            spots.append(p)
        elif rng.random() < 0.01:
            spots.clear()
    return {'cubes': {n: [round(x, 4), round(y, 4), round(rng.uniform(-math.pi, math.pi), 4)] for n, (x, y) in zip(CUBES, spots)},
            'box': [*BOXES[seed % len(BOXES)], 0.0]}


class Client(Node):
    def __init__(self):
        super().__init__('smoke')
        self.skills = {}
        self.srv = {'reset': self.create_client(ResetScene, '/sim/reset'),
                    'truth': self.create_client(GetGroundTruth, '/sim/ground_truth')}
        for n, c in self.srv.items():
            if not c.wait_for_service(timeout_sec=60):
                sys.exit(f'/sim {n} is not available; is cell.launch.py running?')

    def result(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError
        return future.result()

    def reset(self, scene):
        return self.result(self.srv['reset'].call_async(ResetScene.Request(scene_json=json.dumps(scene))), 60)

    def truth(self):
        return json.loads(self.result(self.srv['truth'].call_async(GetGroundTruth.Request()), 20).state_json)

    def skill(self, name, xyz_yaw=None, **fields):
        if name not in self.skills:
            self.skills[name] = ActionClient(self, Skill, f'/skills/{name}')
            if not self.skills[name].wait_for_server(timeout_sec=60):
                sys.exit(f'/skills/{name} is not available')
        goal = Skill.Goal(**fields)
        if xyz_yaw:
            x, y, z, yaw = map(float, xyz_yaw)
            goal.target.position.x, goal.target.position.y, goal.target.position.z = x, y, z
            goal.target.orientation.z, goal.target.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        handle = self.result(self.skills[name].send_goal_async(goal), 30)
        return self.result(handle.get_result_async(), 180).result


def run_scene(c, seed, scene, prefix):
    r = c.reset(scene)
    if not r.success:
        print(f'scene {seed}: reset failed: {r.message}')
        return []
    r = c.skill('home')
    if not r.success:
        print(f'scene {seed}: home failed: {r.failure_code} {r.message}')
    rows, recording = [], None
    bx, by, byaw = scene['box']
    for cube, (x, y, yaw) in scene['cubes'].items():
        steps = [('approach', dict(xyz_yaw=(x, y, 0.02, yaw))), ('grasp', dict(xyz_yaw=(x, y, 0.02, yaw))), ('carry', {})]
        if recording:
            steps.append(('replay', dict(recording=recording)))
        else:
            steps.append(('place_at', dict(xyz_yaw=(bx, by, RELEASE_Z, byaw), record_as=f'{prefix}_{seed}')))
        sim = plan = 0.0
        code = note = ''
        for name, kw in steps:
            r = c.skill(name, **kw)
            sim, plan = sim + r.sim_duration, plan + r.plan_wall_s
            if not r.success:
                code, note = f'{name}:{r.failure_code}', r.message
                c.skill('home')
                break
        if name == 'place_at' and not code:
            recording = f'{prefix}_{seed}'
        rows.append([seed, cube, f'({x:.3f}, {y:.3f})', f'{math.degrees(yaw):.0f}', name if not code else '-', sim, plan, code, note])
    c.skill('home')
    truth = c.truth()
    for row in rows:
        row.insert(5, row[1] in truth['in_box'])
        row.append('({:.3f}, {:.3f}, {:.3f})'.format(*truth['cubes'][row[1]]))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seeds', type=int, nargs='+', default=[1])
    ap.add_argument('--prefix', default='smoke_drop', help='recording name prefix')
    args = ap.parse_args()
    rclpy.init()
    c, rows, scenes = Client(), [], 0
    for seed in args.seeds:
        got = run_scene(c, seed, random_scene(seed), args.prefix)
        rows += got
        scenes += 1
    print(f'{"scene":>5} {"cube":<12} {"x, y":<16} {"yaw":>5} {"drop":<9} {"in box":<6} {"sim s":>6} {"plan s":>6}  {"final x, y, z":<23} failure')
    for s, cube, xy, yaw, how, ok, sim, plan, code, note, end in rows:
        print(f'{s:>5} {cube:<12} {xy:<16} {yaw:>5} {how:<9} {"yes" if ok else "NO":<6} {sim:6.1f} {plan:6.2f}  {end:<23} {code} {note}')
    good, total = sum(bool(r[5]) for r in rows), 4 * scenes
    print(f'{good}/{total} cubes in the box (ground truth), {sum(bool(r[8]) for r in rows)} skill failures')
    rclpy.shutdown()
    sys.exit(0 if good == total else 1)


if __name__ == '__main__':
    main()
