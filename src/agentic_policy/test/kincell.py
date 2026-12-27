"""Kinematic stand-in for StressIO and World in one: arm paths, cubes, boxes, camera and sensor. No physics, no ROS."""
import contextlib
import json
import math
from types import SimpleNamespace

import numpy as np

from agentic_policy.stress.tasks import CARRY_TIP, HOME_TIP, in_box
from agentic_policy.synthetic import default_camera

DT, V = 0.04, 0.4


class KinCell:
    def __init__(self, rec_dir):
        self.rec_dir, self.t, self.wall, self.d, self.dark, self.sensor = rec_dir, 0.0, 1000.0, None, False, False
        self.tip, self.width, self.held, self.fail, self.stop_below = HOME_TIP, 0.075, None, 0, False
        self.cubes, self.boxes, self.yaws = {}, {}, {}

    # -- World
    def reset(self, scene):
        self.scene, self.held, self.tip, self.width = scene, None, HOME_TIP, 0.075
        self.cubes = {n: (p[0], p[1], 0.02) for n, p in scene['cubes'].items()}
        self.yaws = {n: p[2] for n, p in scene['cubes'].items()}
        self.boxes = {n: tuple(b) for n, b in scene['boxes'].items()}

    def truth(self):
        return dict(cubes=dict(self.cubes), boxes=dict(self.boxes))

    def final(self):
        hits = {n: b for n, p in self.cubes.items() for b, q in self.boxes.items() if in_box(p[0], p[1], q)}
        return dict(cubes=self.cubes, in_box=sorted(hits), in_boxes=hits)

    @contextlib.contextmanager
    def watch(self, d):
        self.d = d
        yield SimpleNamespace(rtf=1.0)
        d.close()
        self.d = None

    def disturb(self, what):
        for n, (x, y, yaw) in what.get('cubes', {}).items():
            self.cubes[n], self.yaws[n] = (x, y, 0.02), yaw
            self.held = None if self.held == n else self.held
        for n, b in what.get('boxes', {}).items():
            old, self.boxes[n] = self.boxes[n], tuple(b)
            for k, p in self.cubes.items():
                if in_box(p[0], p[1], old) and p[2] < 0.08:
                    self.cubes[k] = (p[0] + b[0] - old[0], p[1] + b[1] - old[1], p[2])
        return True

    def camera_dark(self, on): self.dark = on
    def fail_plan(self): self.fail = 1
    def _set(self, on): self.sensor = on

    # -- StressIO; `intrusion` is a question for a policy and a command of the Disturber
    def intrusion(self, on=None):
        if on is None:
            return self.sensor
        self.sensor = on

    def tick(self):
        self.t, self.wall = self.t + DT, self.wall + DT
        if self.held:
            self.cubes[self.held] = self.tip
        if self.d:
            self.d.sample(self.t, self.tip, self.width, self.truth(), self.wall)

    def think(self, seconds):
        for _ in range(int(seconds / DT)):
            self.tick()

    def sleep_sim(self, s): self.think(s)
    def status(self, t): pass
    def camera(self): return default_camera()
    def gripper_width(self): return self.width

    def image(self):
        return np.zeros((720, 960, 3), np.uint8)

    def wait_clear(self, seconds):
        end = self.t + seconds
        while self.sensor and self.t < end:
            self.tick()
        return not self.sensor

    def go(self, *p):
        while math.dist(self.tip, p) > 1e-6:
            while self.stop_below and self.sensor:
                self.tick()
            k = min(1.0, V * DT / math.dist(self.tip, p))
            self.tip = tuple(a + k * (b - a) for a, b in zip(self.tip, p))
            self.tick()

    def skill(self, name, x=0.0, y=0.0, z=0.0, yaw=0.0, value=0.0, recording='', record_as=''):
        t0, code = self.t, ''
        try:
            getattr(self, 's_' + name)(x, y, z, recording, record_as)
        except RuntimeError as e:
            code = str(e)
        return dict(skill=name, success=not code, failure_code=code, message='', sim_duration=self.t - t0, plan_wall_s=0.0, gripper_width=self.width)

    def plan(self):
        if self.fail:
            self.fail = 0
            if self.d:
                self.d.plan_failed(self.t)
            raise RuntimeError('no_plan')

    def open(self):
        if self.held:
            in_a_box = any(in_box(*self.tip[:2], b) for b in self.boxes.values())
            self.cubes[self.held] = (*self.tip[:2], 0.03 if in_a_box else 0.02)
        self.held, self.width = None, 0.075

    def s_home(self, *_):
        self.open(), self.plan(), self.go(*HOME_TIP)

    def s_approach(self, x, y, z, *_):
        self.open(), self.plan(), self.go(x, y, z + 0.10), self.think(0.3)

    def s_grasp(self, x, y, z, *_):
        self.go(x, y, z)
        self.held = next((n for n, p in self.cubes.items() if math.dist(p[:2], (x, y)) < 0.012), None)
        self.width = 0.04 if self.held else 0.075
        if not self.held:
            raise RuntimeError('missed_grasp')

    def keep(self):
        if not self.held:
            self.width = 0.075
            raise RuntimeError('dropped')

    def s_carry(self, *_):
        self.keep(), self.plan(), self.go(*self.tip[:2], 0.12), self.think(0.2), self.keep(), self.go(*CARRY_TIP), self.keep()

    def s_move_to(self, x, y, z, *_):
        self.go(*self.tip[:2], max(0.12, self.tip[2])), self.keep(), self.go(x, y, z), self.keep()

    def s_place_at(self, x, y, z, _r, record_as):
        self.keep(), self.plan(), self.go(x, y, z), self.keep(), self.open(), self.go(*CARRY_TIP)
        if record_as:
            (self.rec_dir / f'{record_as}.json').write_text(json.dumps(dict(env_signature=dict(box=[x, y, 0.0]))))

    def s_replay(self, _x, _y, _z, recording, _):
        f = self.rec_dir / f'{recording}.json'
        if not f.exists():
            raise RuntimeError('no_recording')
        x, y, _ = json.loads(f.read_text())['env_signature']['box']
        self.keep(), self.go(x, y, 0.12), self.keep(), self.open(), self.go(*CARRY_TIP)
