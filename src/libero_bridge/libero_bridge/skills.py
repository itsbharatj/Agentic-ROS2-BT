"""The contract's skills for LIBERO's Panda arm. No ROS in here.

Every motion is a sequence of LIBERO's own actions (delta OSC_POSE at 20 Hz, gripper -1 open / +1 close). There is no motion
planner: moves are straight lines, so planning time is zero. The skills know the robot's own state, the goal and the fixed
general heights below. They never see object poses.
"""
import json
import math
import os
import re
import time
from pathlib import Path

import numpy as np

DT = 0.05
POS_SCALE, ROT_SCALE = 0.05, 0.5             # LIBERO's OSC_POSE limits per action
GAIN = 2.0
OPEN = 0.08                                  # the Panda gripper's full opening
APPROACH = 0.10
R0 = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.0]])  # tool pointing down with the fingers opening along world y (yaw 0)

# Heights chosen once for every object, from the basket and the tallest thing the arm should handle here. An object stood on the
# floor when it was gripped, so it reaches exactly the grasp height below the fingertips, and the grasp is GRASP_DEPTH
# (see agentic_policy.basket) below the top.
RIM = 0.14                                   # basket rim
MAX_HANG = 0.165                             # a 0.195 m tall object held 0.030 below its top
SAFE_Z = 0.25                                # empty gripper over standing objects
CARRY_POSE = (-0.05, 0.05, 0.34, 0.0)        # RIM + MAX_HANG + margin: any held object passes over the rim
LOOK_POSE = (-0.10, 0.05, 0.62, 0.0)         # home: the wrist camera sees the floor and the basket from above
WORKSPACE = ((-0.35, 0.35), (-0.42, 0.42), (0.008, 0.65))
MAX_EARLY = 0.012                            # contact higher than this above the grasp height: a finger stands on something
HELD_MIN = 0.006                             # fingers closed on nothing end below this
HELD_MAX = OPEN - 0.004                      # fingers that stay this wide open did not close at all
PROBE_RISE = 0.06                            # after a drop: rise this much, then close on the way up to feel whether the item left
STUCK = 'the item did not leave the open gripper; it is held again at the carry pose'
NAMES = ('home', 'approach', 'grasp', 'carry', 'place_at', 'replay', 'move_to', 'set_gripper')


class SkillError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ R0


def yaw_of(rot):
    return math.atan2(-rot[0][0], rot[1][0])


def rotvec(r):
    w = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2
    s, c = np.linalg.norm(w), (np.trace(r) - 1) / 2
    if s < 1e-9:
        return np.zeros(3)
    return w / s * math.atan2(s, c)


def record_path(folder, name):
    if not re.fullmatch(r'[A-Za-z0-9_-]+', name):
        raise SkillError('no_recording', f'bad recording name {name!r}')
    return Path(folder) / f'{name}.json'


class Arm:
    """step(action) -> robot state dict; on_step(state) is called after every step; cancelled() -> bool"""

    def __init__(self, step, recordings_dir, on_step=lambda s: None, cancelled=lambda: False):
        self._step, self.dir, self.on_step, self.cancelled = step, recordings_dir, on_step, cancelled
        self.s, self.grip, self.holding, self.samples = None, -1.0, False, None

    def reset(self, state):
        self.s, self.grip, self.holding, self.samples = state, -1.0, False, None

    # ---- motion
    def step(self, goal_pos, goal_rot):
        """One LIBERO action towards an absolute tool pose (limited to what one action can ask for)."""
        if self.cancelled():
            raise SkillError('aborted', 'cancelled')
        a = np.zeros(7)
        cur = np.array(self.s['rot'])
        a[:3] = (np.asarray(goal_pos) - self.s['tip']) / POS_SCALE
        a[3:6] = rotvec(np.asarray(goal_rot) @ cur.T) / ROT_SCALE
        for part in (a[:3], a[3:6]):
            part /= max(1.0, np.abs(part).max())  # scale, not clip: keeps the line straight
        a[6] = self.grip
        if self.samples is not None:
            self.samples.append(dict(goal=list(map(float, goal_pos)), rot=np.asarray(goal_rot).tolist(), grip=self.grip,
                                     joints=self.s['joints'], tip=self.s['tip']))
        self.s = self._step([float(v) for v in a])
        self.on_step(self.s)

    def tip(self):
        return (*self.s['tip'], yaw_of(self.s['rot']))

    def turn(self, yaw):
        """The gripper looks the same half a turn on: take the nearer one that keeps the wrist inside +-100 degrees."""
        now = self.tip()[3]
        c = [yaw + k * math.pi for k in (-2, -1, 0, 1, 2)]
        return min([v for v in c if abs(v) <= math.radians(100)], key=lambda v: abs(v - now))

    def line(self, x, y, z, yaw, tol=0.003, exact=True):
        """Straight line of the fingertips. exact=False: a via point, passed without stopping."""
        goal, rot = np.array([x, y, z]), rotation(yaw)
        tol, start = tol if exact else 0.03, np.linalg.norm(goal - self.s['tip'])
        best, since = 9.0, 0
        for _ in range(int(40 + start / 0.1 / DT)):
            err = goal - self.s['tip']
            turn = rotvec(rot @ np.array(self.s['rot']).T)
            d = max(np.linalg.norm(err), 0.05 * np.linalg.norm(turn))
            if d < tol:
                return
            since = 0 if d < best - 5e-4 else since + 1
            best = min(best, d)
            if since > 12:  # 0.6 s without getting closer
                break
            pos = np.array(self.s['tip']) + GAIN * err
            half = np.linalg.norm(turn)
            step_rot = rot if half < 1e-6 else _axis_rot(turn / half, min(GAIN * half, 1.0)) @ np.array(self.s['rot'])
            self.step(pos, step_rot)
        if best > max(tol, 0.010):
            raise SkillError('no_plan', f'the fingertips stopped {1000 * np.linalg.norm(goal - self.s["tip"]):.0f} mm from '
                                        f'({x:.3f}, {y:.3f}, {z:.3f}): blocked or out of reach')

    def hold(self, n):
        pos, rot = np.array(self.s['tip']), np.array(self.s['rot'])
        for _ in range(n):
            self.step(pos, rot)

    def over(self, x, y, z, yaw):
        """Lift, go sideways above everything that stands around, come down."""
        px, py, pz, now = self.tip()
        yaw = self.turn(yaw)
        if math.hypot(x - px, y - py) > 0.02:
            if pz < SAFE_Z - 0.02:
                self.line(px, py, SAFE_Z, now, exact=False)
            top = max(z, SAFE_Z)
            self.line(x, y, top, yaw, exact=top == z)
        self.line(x, y, z, yaw)

    # ---- gripper
    def open(self, opening=OPEN):
        self.holding, target = False, min(opening, OPEN) - 0.003
        if self.s['width'] < target:
            self.grip = -1.0
            self._until(lambda: self.s['width'] >= target, 20)
        if opening < OPEN - 0.003:
            self.grip = 0.0  # LIBERO's gripper keeps its position command at 0

    def close(self, opening=0.0):
        self.grip = 1.0
        last, still = self.s['width'], 0
        pos, rot = np.array(self.s['tip']), np.array(self.s['rot'])
        for i in range(30):
            self.step(pos, rot)
            w = self.s['width']
            if w <= opening + 0.002:
                break
            still = still + 1 if abs(w - last) < 3e-4 else 0
            last = w
            if i > 4 and still >= 3:
                break
        if opening > 0 and self.s['width'] <= opening + 0.002:
            self.grip = 0.0
            self.holding = False
        else:
            self.holding = self.feels_item()
        return self.holding

    def feels_item(self):
        """From the finger position alone, with the fingers pressing."""
        return HELD_MIN < self.s['width'] < HELD_MAX

    def _until(self, cond, n):
        pos, rot = np.array(self.s['tip']), np.array(self.s['rot'])
        for _ in range(n):
            if cond():
                return True
            self.step(pos, rot)
        return cond()

    def held(self):
        return self.holding and self.feels_item()

    def need_held(self, where):
        if not self.held():
            self.holding = False
            raise SkillError('dropped', f'the object was lost {where}')

    # ---- skills
    def run(self, name, target=(0, 0, 0, 0), value=0.0, recording='', record_as=''):
        """-> result dict with the contract's fields"""
        r = dict(success=False, failure_code='', message='ok', plan_wall_s=0.0)
        n0 = self.s['steps']
        try:
            if name in ('approach', 'grasp', 'place_at', 'move_to'):
                self.check(target)
            fn = getattr(self, 'do_' + name)
            args = dict(approach=(target,), grasp=(target,), place_at=(target, record_as), move_to=(target,), replay=(recording,),
                        set_gripper=(value,)).get(name, ())
            r['message'] = fn(*args) or 'ok'
            r['success'] = True
        except SkillError as e:
            r.update(failure_code=e.code, message=str(e))
            if e.code == 'dropped':
                try:
                    self.open()
                except SkillError:
                    pass
        self.samples = None
        r.update(sim_duration=(self.s['steps'] - n0) * DT, gripper_width=self.s['width'])
        return r

    @staticmethod
    def check(t):
        if not all(math.isfinite(v) for v in t):
            raise SkillError('no_plan', 'target is not a number')
        for v, (lo, hi), axis in zip(t, WORKSPACE, 'xyz'):
            if not lo <= v <= hi:
                raise SkillError('no_plan', f'target {axis}={v:.3f} is outside the workspace [{lo}, {hi}]')

    def do_home(self):
        self.open()
        self.over(*LOOK_POSE)

    def do_approach(self, t):
        self.open()
        self.over(t[0], t[1], t[2] + APPROACH, t[3])

    def do_grasp(self, t):
        x, y, z, yaw = t
        px, py, pz, _ = self.tip()
        if math.hypot(px - x, py - y) > 0.03 or pz < z - 0.005:
            raise SkillError('bad_start', 'the gripper is not above the target; approach first')
        if self.s['width'] < OPEN - 0.01:
            self.open()
        yaw, note = self.turn(yaw), ''
        try:
            self.line(x, y, z, yaw)
        except SkillError as e:
            if e.code != 'no_plan':
                raise
        px, py, pz, _ = self.tip()
        if pz > z + 0.004:  # the hand touched something on the way down: stop pressing and close there
            note = f'touched something {1000 * (pz - z):.0f} mm above the target height; closed there'
            for _ in range(4):
                self.step((px, py, pz + 0.004), rotation(yaw))
        early = pz > z + MAX_EARLY
        if early:
            note = note.replace('closed there', 'a finger probably stands on it')
        if early or not self.close():
            w = self.s['width']
            self.open()
            self.line(px, py, pz + APPROACH, yaw)
            why = note if early else 'the fingers did not close' if w >= HELD_MAX else f'fingers closed to {w:.3f} m, nothing between them. {note}'.strip()
            raise SkillError('missed_grasp', f'{why}; opened and lifted again')
        return note

    def do_carry(self):
        if not self.held():
            raise SkillError('dropped', 'nothing is held')
        x, y, _, yaw = self.tip()
        self.line(x, y, CARRY_POSE[2], yaw, exact=False)
        self.need_held('while lifting')
        self.line(*CARRY_POSE)
        self.hold(2)
        self.need_held('on the way to the carry pose')

    def at_carry(self):
        x, y, z, yaw = self.tip()
        return math.dist((x, y, z), CARRY_POSE[:3]) < 0.01 and abs(yaw - CARRY_POSE[3]) < 0.05

    def do_place_at(self, t, record_as):
        path = record_path(self.dir, record_as) if record_as else None
        if not self.held():
            raise SkillError('dropped', 'nothing is held')
        x, y, z, yaw = t
        yaw, record = self.turn(yaw), bool(path) and self.at_carry()
        if record:
            self.samples = []
        px, py, pz, now = self.tip()
        if pz < CARRY_POSE[2] - 0.03:  # a put-back after a failed carry
            self.line(px, py, CARRY_POSE[2], now, exact=False)
        self.line(x, y, max(z, CARRY_POSE[2]), yaw, tol=0.005)
        self.line(x, y, z, yaw)
        self.need_held('before the release point')
        self.open()
        self.hold(2)
        opened = self.s['width'] > OPEN - 0.01
        stuck = z >= RIM and self.stuck_after_drop(x, y, z, yaw)  # a put-back on the floor would only grip the item again
        self.line(x, y, max(z, CARRY_POSE[2]), yaw, exact=False)
        self.line(*CARRY_POSE)
        if stuck:
            raise SkillError('place_failed', STUCK)
        self.open()
        samples, self.samples = self.samples, None
        if not opened:
            raise SkillError('place_failed', 'the gripper did not open')
        if path and not record:
            return 'placed; not recorded because the arm did not start at the carry pose'
        if record:
            d = dict(name=record_as, joints=[s['joints'] for s in samples], gripper=[s['grip'] for s in samples],
                     times=[i * DT for i in range(len(samples))], created=time.time(),
                     env_signature=dict(box=[round(x, 4), round(y, 4), round(yaw, 4)]), robot='libero_panda_osc_pose',
                     goals=[[*s['goal'], *np.ravel(s['rot']).tolist()] for s in samples], tips=[s['tip'] for s in samples])
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(d))
            os.replace(tmp, path)
            return f'recorded {path}'

    def stuck_after_drop(self, x, y, z, yaw):
        """An item can cling to an open finger. Close once while still over the basket: if the fingers meet something, the item is
        still there, and is held again. Otherwise the gripper opens on the way back."""
        self.line(x, y, z + PROBE_RISE, yaw, exact=False)
        self.grip = 1.0
        self.line(x, y, max(z, CARRY_POSE[2]), yaw, exact=False)
        self.close()
        if not self.holding:
            self.grip = -1.0
        return self.holding

    def do_replay(self, name):
        """Send the recorded tool goals again, step by step. They are absolute, so small start errors do not add up."""
        path = record_path(self.dir, name)
        try:
            d = json.loads(path.read_text())
            goals, grips, tips, joints = d['goals'], d['gripper'], d['tips'], d['joints']
            if d.get('robot') != 'libero_panda_osc_pose' or not len(goals) == len(grips) == len(tips) == len(joints) > 0:
                raise ValueError('not a recording of this arm')
        except FileNotFoundError:
            raise SkillError('no_recording', f'no recording {name!r} in {self.dir}') from None
        except (ValueError, KeyError, TypeError) as e:
            raise SkillError('no_recording', f'{path}: {e}') from e
        off = max(abs(a - b) for a, b in zip(self.s['joints'], joints[0]))
        if math.dist(self.s['tip'], tips[0]) > 0.02 or off > 0.10:
            raise SkillError('bad_start', f'the arm is {off:.2f} rad / {1000 * math.dist(self.s["tip"], tips[0]):.0f} mm from the '
                                          'start of the recording')
        if not self.held():
            raise SkillError('dropped', 'nothing is held')
        dropped = stuck = False
        for g, grip, tip in zip(goals, grips, tips):
            if math.dist(self.s['tip'], tip) > 0.03:
                raise SkillError('aborted', 'the arm left the recorded path')
            if grip < 0 and self.grip > 0 and not dropped:
                self.need_held('before the release point')
                self.holding, dropped = False, True
            elif grip < 0 and self.grip > 0 and not stuck:  # end of the check that place_at makes after a drop
                stuck = self.holding = self.feels_item()
            self.grip = 1.0 if stuck else grip
            self.step(g[:3], np.array(g[3:]).reshape(3, 3))
        if stuck:
            raise SkillError('place_failed', STUCK)
        if self.s['width'] < OPEN - 0.01:
            raise SkillError('place_failed', 'the gripper did not open')

    def do_move_to(self, t):
        was = self.held()
        self.line(t[0], t[1], t[2], self.turn(t[3]))
        if was:
            self.need_held('during the move')

    def do_set_gripper(self, v):
        if not (math.isfinite(v) and 0.0 <= v <= 0.09):
            raise SkillError('aborted', f'opening {v} is outside 0..0.09 m')
        if v < self.s['width'] - 0.003:
            if self.held() and self.grip > 0:
                return 'something is held'
            return 'something is held' if self.close(v) else 'closed, nothing held'
        self.open(v)
        self.hold(2)


def _axis_rot(k, a):
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
