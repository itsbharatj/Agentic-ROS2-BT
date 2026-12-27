#!/usr/bin/env python3
"""Mock of all /skills/* servers and /agent/locate, with scriptable failures. No simulator needed.

It keeps a tiny model of the table (cubes, box, what is held, where the arm is) so that a tree that
does something physically silly shows up in `violations`.

Standalone:  ros2 run bt_executor mock_skills.py --script '{"grasp": ["missed_grasp"]}'
"""
import argparse
import json
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from agentic_bt_interfaces.action import Skill
from agentic_bt_interfaces.srv import Locate

SKILLS = ('home', 'approach', 'grasp', 'carry', 'place_at', 'replay', 'move_to', 'set_gripper')
CUBES = {'cube_red': (0.26, -0.20, 0.0), 'cube_green': (0.40, -0.15, 0.3),
         'cube_blue': (0.28, 0.0, 0.6), 'cube_yellow': (0.40, 0.05, -0.4)}
BOX = (0.30, 0.27, 0.0)
SIM_DURATION, PLAN_WALL_S = 1.5, 0.25


class MockSkills(Node):
    def __init__(self, ns='', omit=(), duration=0.02, name='mock_skills'):
        super().__init__(name)
        self.duration = duration
        self.lock = threading.Lock()
        self.reset()
        group = ReentrantCallbackGroup()
        self.servers = [
            ActionServer(self, Skill, f'{ns}/skills/{s}',
                         execute_callback=lambda gh, s=s: self._execute(s, gh),
                         cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
            for s in SKILLS if s not in omit]
        if 'locate' not in omit:
            self.create_service(Locate, f'{ns}/agent/locate', self._locate, callback_group=group)

    def reset(self, script=None, cubes=None, recordings=(), boxes=None):
        """script: {skill or 'locate': list or callable}.

        A list is used up call by call; a callable gets the goal. Each item is '' (work normally),
        a failure code, 'hang' (run until cancelled), 'hang_released' (same, but the held cube is
        already in the box) or, for locate, 'fail' or a raw JSON string.
        boxes: {name: (x, y, yaw)}; then the look also reports "boxes".
        """
        with self.lock:
            self.boxes, self.placed = dict(boxes or {}), {}
            self.script = dict(script or {})
            self.table = dict(CUBES if cubes is None else cubes)
            self.in_box, self.held, self.pose = [], None, 'unknown'
            self.recordings = set(recordings)
            self.calls, self.violations = [], []   # calls: (skill, code)
            self.goals, self.cancelled, self.busy = [], [], 0

    def names(self):
        return [c[0] for c in self.calls]

    def _scripted(self, key, goal=None):
        s = self.script.get(key)
        if callable(s):
            return s(goal) or ''
        return s.pop(0) if s else ''

    def _nearest(self, target):
        for name, (x, y, _) in self.table.items():
            if math.hypot(x - target.position.x, y - target.position.y) < 0.015:
                return name
        return None

    def _open(self, where):
        """The gripper opens: a held cube falls to where the arm is."""
        if self.held:
            self.violations.append(f'{where} opened the gripper while holding {self.held}')
            self.table[self.held] = CUBES[self.held]
            self.held = None

    def _execute(self, skill, gh):
        goal, res = gh.request, Skill.Result()
        with self.lock:
            self.busy += 1
            if self.busy > 1:
                self.violations.append(f'{skill} started while another skill was running')
            self.goals.append((skill, goal))
            code = self._scripted(skill, goal)
        end = time.monotonic() + (60 if code.startswith('hang') else self.duration)
        while time.monotonic() < end and not gh.is_cancel_requested:
            time.sleep(0.005)
        with self.lock:
            if gh.is_cancel_requested:
                if code == 'hang_released':
                    self.in_box.append(self.held)
                    self.held = None
                # like the real skills: grasp and place_at can go on from where the arm stopped
                code, self.pose = 'aborted', {'grasp': 'above', 'place_at': 'carry'}.get(skill, 'stopped')
                self.cancelled.append(skill)
            else:
                code = self._apply(skill, goal, code)
            self.calls.append((skill, code))
            self.busy -= 1
            res.gripper_width = 0.04 if self.held else 0.09 if skill != 'grasp' else 0.0
        res.success, res.failure_code = code == '', code
        res.message = 'mock'
        res.sim_duration, res.plan_wall_s = SIM_DURATION, PLAN_WALL_S
        if gh.is_cancel_requested:
            gh.canceled()
        elif code:
            gh.abort()
        else:
            gh.succeed()
        return res

    def _apply(self, skill, goal, code):
        if code == 'dropped' and self.held:
            self.table[self.held], self.held = CUBES[self.held], None
        if skill == 'replay' and not code and goal.recording not in self.recordings:
            code = 'no_recording'
        if skill == 'replay' and not code and self.pose == 'stopped':
            code, self.pose = 'bad_start', 'carry'  # place_at works from anywhere, so allow it next
        if code:
            if skill not in ('place_at', 'replay'):
                self.pose = 'unknown'
            return code
        if skill == 'home':
            self._open('home')
            self.pose = 'home'
        elif skill == 'approach':
            self._open('approach')
            self.pose = 'above'
        elif skill == 'grasp':
            name = self._nearest(goal.target)
            if self.pose != 'above' or not name:
                return 'missed_grasp'
            self.held = name
            del self.table[name]
            self.pose = 'down'
        elif skill == 'carry':
            if not self.held:
                return 'dropped'
            self.pose = 'carry'
        elif skill in ('place_at', 'replay'):
            if self.pose != 'carry':
                self.violations.append(f'{skill} started away from the carry pose')
            if not self.held:
                self.violations.append(f'{skill} with nothing held')
                return 'place_failed'
            p = goal.target.position
            hit = [n for n, b in self.boxes.items() if math.hypot(p.x - b[0], p.y - b[1]) < 0.05]
            if skill == 'replay' or hit or math.hypot(p.x - BOX[0], p.y - BOX[1]) < 0.05:
                self.placed[self.held] = hit[0] if hit else goal.recording
                self.in_box.append(self.held)
            else:
                self.table[self.held] = (p.x, p.y, 0.0)
            self.held = None
            if goal.record_as:
                self.recordings.add(goal.record_as)
        return ''

    def objects(self):
        extra = {'boxes': {n: dict(x=b[0], y=b[1], z=0.0, yaw=b[2]) for n, b in self.boxes.items()}} \
            if self.boxes else {}
        return {**extra, 'cubes': [dict(name=n, x=x, y=y, z=0.02, yaw=w)
                          for n, (x, y, w) in self.table.items()],
                'box': dict(x=BOX[0], y=BOX[1], z=0.0, yaw=BOX[2]), 'in_box': list(self.in_box)}

    def _locate(self, _req, res):
        with self.lock:
            code = self._scripted('locate')
            self.calls.append(('locate', code))
            if self.pose != 'home':
                self.violations.append('looked while the arm was not home')
            res.success = code != 'fail'
            res.objects_json = code if code not in ('', 'fail') else json.dumps(self.objects())
        return res


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--script', default='{}', help='JSON: {skill: [failure codes]}')
    ap.add_argument('--omit', nargs='*', default=[], help='servers to leave out')
    ap.add_argument('--duration', type=float, default=0.2, help='wall seconds per skill')
    a, _ = ap.parse_known_args()
    rclpy.init()
    node = MockSkills(omit=a.omit, duration=a.duration)
    node.reset(json.loads(a.script))
    ex = MultiThreadedExecutor(4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
