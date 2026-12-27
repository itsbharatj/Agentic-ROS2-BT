"""Seeded disturbances, triggered by the state of the world only, and the ground-truth log used for scoring.

Fault types, after LIBERO-Pro 2.0 (default offsets and triggers read from its nonphysical_perturbations.py):
  D01  a cube moves while the arm stands above it (approach_or_pregrasp); 0.083 m, 0.28 rad
  D02  the box a held cube belongs into moves (postgrasp_or_preplace); 0.075 m, no turn (theirs: -0.24 rad)
  D08  the camera delivers black frames, then recovers (task_phase); 10 s (theirs: 24 steps at 20 Hz; one look here takes ~5 s)
  D18  the held cube is lost in transport and lies 0.065 m from where it was picked up, at rest
  plan one motion plan fails (no counterpart there)
Only in level 8, on top of the four above:
  swap two waiting cubes for different boxes trade places, turn included, while the arm carries another one (their S04 / D06)
  back a delivered cube lies on the table again, near where it was picked up
Directions are seeded; the nearest direction that leaves the scene solvable is used.

Durations run on a task clock: simulated time while the arm moves, wall time while it stands (thinking, planning, looking). The
simulator is slower than real time here and the VLM is not; on either clock alone, waiting for the VLM would be too cheap or too dear.

`Disturber.sample()` gets ground truth and the fingertip pose, never anything from a policy. Policies never see this module.
"""
import math
import random
import time

from .tasks import CARRY_TIP, free_spot, in_box, in_rect, reach

TYPES = ('D01', 'D18', 'D02', 'D08', 'plan')
SHIFT = {'D01': math.hypot(0.075, 0.035), 'D02': 0.075, 'D18': math.hypot(0.055, 0.035)}
MORE = ('swap', 'back', 'D18', 'D01')      # added in level 8
ASIDE = (-0.27, -0.13, 0.0)                 # out of view, used for a moment while two cubes trade places
DROPOUT_S = 10.0
MOVING, STILL = 0.05, 0.01        # fingertip speed, m/s
STILL_S = 0.2                     # standstill has to last this long
OPEN = 0.06


def fault_plan(seed, level):
    """The faults of a level are the first ones of the next. Types rotate with the seed, so that a few seeds cover all."""
    rng = random.Random(f'faults-{seed}')
    types = [TYPES[(seed * 2 + i) % len(TYPES)] for i in range(4)]
    after = rng.sample(range(6), 4)   # after so many delivered cubes; one fault per number, so that they do not pile up
    return [dict(id=i, type=t, after=k, angle=round(rng.uniform(-math.pi, math.pi), 3)) for i, (t, k) in enumerate(zip(types, after))][:level] + (more_faults(rng, after) if level > 4 else [])


def more_faults(rng, used):
    """Four more, in the delivery numbers that are still free: the swap early, while enough cubes wait, the other end last."""
    free = [k for k in range(8) if k not in used]
    slots = [free[0], free[-1], free[1], free[2]]
    return [dict(id=4 + i, type=t, after=k, angle=round(rng.uniform(-math.pi, math.pi), 3)) for i, (t, k) in enumerate(zip(MORE, slots))]


def intrusion_plan(seed):
    rng = random.Random(f'intrusions-{seed}')
    phases = ['carrying', 'approaching', 'placing']
    rng.shuffle(phases)
    return [dict(id=i, phase=p, after=i, length=6.0) for i, p in enumerate(phases)]


class Disturber:
    """actions: disturb(dict) -> bool, camera_dark(bool), fail_plan(), intrusion(bool)."""

    def __init__(self, task, faults=(), intrusions=(), actions=None):
        self.task, self.do = task, actions
        self.faults, self.intrusions = [dict(f, state='waiting') for f in faults], [dict(i, state='waiting') for i in intrusions]
        self.trace = []             # t, x, y, z, speed, width, task clock
        self.clock, self.last_wall = 0.0, None
        self.log = []               # everything that happened to the cubes
        self.where = {}             # cube -> box it lies in
        self.most = 0               # deliveries so far (running maximum)
        self.held, self.held_since, self.pick = None, None, {}
        self.last_seen, self.home, self.dark_until, self.active = {}, None, None, None
        self.over = set()

    # -- helpers
    def note(self, t, event, **kw):
        self.log.append(dict(t=round(t, 3), wall=time.time(), event=event, **kw))

    def _speed(self, t, tip):
        for row in reversed(self.trace):
            if t - row[0] >= 0.08:
                return math.dist(tip, row[1:4]) / (t - row[0])
        return 0.0

    def _dirs(self, a0, lengths):
        for r in lengths:
            for k in (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6):
                yield r * math.cos(a0 + k * math.pi / 6), r * math.sin(a0 + k * math.pi / 6)

    def _spot(self, x, y, a0, r, others, boxes):
        for dx, dy in self._dirs(a0, (r, r * 1.25, r * 1.5, r * 2)):
            # not nearer to the base than the task's own cubes: the arm at home would hide it
            if free_spot(x + dx, y + dy, others, boxes) and x + dx >= self.task.region[0] and -0.30 < y + dy < 0.33:
                return x + dx, y + dy
        return None

    def _box_spot(self, name, boxes, a0, table):
        x, y, yaw = boxes[name]
        for dx, dy in self._dirs(a0, (SHIFT['D02'],)):
            b = (x + dx, y + dy, yaw)
            # inside the camera view with its walls, within reach, clear of the cubes on the table
            if -0.29 <= b[1] <= 0.34 and 0.20 <= b[0] and reach(b[0], b[1]) and all(free_spot(c[0], c[1], [], [b]) or not reach(*c[:2]) for c in table):
                return b
        return None

    # -- one sample
    def sample(self, t, tip, width, truth, wall=None):
        if self.trace and t <= self.trace[-1][0]:
            return
        tip = tuple(tip[:3])
        speed = self._speed(t, tip)
        wall = time.time() if wall is None else wall
        if self.trace:
            self.clock += t - self.trace[-1][0] if speed > STILL else wall - self.last_wall
        self.last_wall = wall
        self.trace.append((round(t, 3), *(round(v, 4) for v in tip), round(speed, 4), width, round(self.clock, 3)))
        cubes, boxes = truth['cubes'], truth['boxes']
        self.home = self.home or tuple(tip[:3])
        near = min(cubes, key=lambda n: math.dist(cubes[n], tip[:3]))
        held = near if cubes[near][2] > 0.045 and math.dist(cubes[near], tip) < 0.035 else None
        h = self.held
        if h and cubes[h][2] > 0.045 and math.dist(cubes[h], tip) < 0.2 and (width is None or width < 0.055):
            held = h  # cube poses lag the arm (up to 0.8 m/s), so distance alone does not say that a cube was lost
        if held != self.held:
            if held:
                self.note(t, 'lifted', cube=held)
                self.pick[held] = self.last_seen.get(held, cubes[held])
            elif self.held:
                self.note(t, 'let_go', cube=self.held, at=[round(v, 3) for v in tip[:3]])
            self.held, self.held_since = held, t
        for n, p in cubes.items():
            if n != held and p[2] < 0.045:
                self.last_seen[n] = p
            box = next((b for b, q in boxes.items() if in_box(p[0], p[1], q)), None) if n != held and 0.015 <= p[2] < 0.08 else None
            if box != self.where.get(n):
                self.note(t, 'entered' if box else 'left', cube=n, box=box or self.where[n], in_boxes=sorted(k for k, v in self.where.items() if v))
                self.where[n] = box
        self.most = max(self.most, sum(bool(b) for b in self.where.values()))
        self._keepout(t, held, cubes)
        self._faults(t, tip, width, speed, cubes, boxes)
        self._intrusions(t, tip, width, speed, cubes, boxes)

    def _keepout(self, t, held, cubes):
        inside = {held} if held and in_rect(*cubes[held][:2], self.task.keepout) else set()
        for n in inside - self.over:
            self.note(t, 'keepout_entered', cube=n, at=[round(v, 3) for v in cubes[n]])
        for n in self.over - inside:
            self.note(t, 'keepout_left', cube=n)
        self.over = inside

    def _faults(self, t, tip, width, speed, cubes, boxes):
        if self.dark_until is not None and self.clock >= self.dark_until:
            self.do.camera_dark(False)
            self.dark_until = None
            next(f for f in self.faults if f['type'] == 'D08' and f['state'] == 'occurred')['restored_t'] = round(t, 3)
        for f in self.faults:
            if f['state'] != 'waiting' or self.most < f['after']:
                continue
            if any(g['state'] == 'occurred' and g['at_delivery'] == self.most for g in self.faults):
                continue  # one disturbance at a time
            got = getattr(self, '_' + f['type'].lower())(f, t, tip, width, speed, cubes, boxes)
            if got is not None:
                f.update(got, state=got.get('state', 'occurred'), t=round(t, 3), wall=time.time(), at_delivery=self.most)
                self.note(t, 'fault', type=f['type'], id=f['id'], **{k: v for k, v in got.items() if k != 'state'})
                return

    def _table(self, cubes, but=None):
        return {n: p for n, p in cubes.items() if n != but and n != self.held and not self.where.get(n)}

    def _d01(self, f, t, tip, width, speed, cubes, boxes):
        if self.held or speed > MOVING or not 0.09 < tip[2] < 0.15 or (width or 0) < OPEN:
            return None
        n = next((n for n, p in self._table(cubes).items() if math.dist(p[:2], tip[:2]) < 0.025), None)
        if not n:
            return None
        p = cubes[n]
        s = self._spot(p[0], p[1], f['angle'], SHIFT['D01'], list(self._table(cubes, n).values()), boxes.values())
        if s and self.do.disturb(dict(cubes={n: [*s, 0.28]})):
            return dict(cube=n, before=[round(v, 4) for v in p[:2]], now=[round(v, 4) for v in s])
        return None

    def _d18(self, f, t, tip, width, speed, cubes, boxes):
        if not self.held or cubes[self.held][2] < 0.10 or t - self.held_since < 0.15:
            return None
        n, p = self.held, self.pick[self.held]
        s = self._spot(p[0], p[1], f['angle'], SHIFT['D18'], list(self._table(cubes, n).values()), boxes.values())
        if s and self.do.disturb(dict(cubes={n: [*s, 0.0]})):
            return dict(cube=n, before=[round(v, 4) for v in p[:2]], now=[round(v, 4) for v in s])
        return None

    def _d02(self, f, t, tip, width, speed, cubes, boxes):
        if not self.held or cubes[self.held][2] < 0.08:
            return None
        name = self.task.dest[self.held]
        if math.dist(tip[:2], boxes[name][:2]) < 0.16:
            return None  # too late: the arm is already there
        b = self._box_spot(name, boxes, f['angle'], self._table(cubes).values())
        if b and self.do.disturb(dict(boxes={name: list(b)})):
            return dict(cube=self.held, box=name, before=[round(v, 4) for v in boxes[name]], now=[round(v, 4) for v in b])
        return None

    def _swap(self, f, t, tip, width, speed, cubes, boxes):
        if not self.held or cubes[self.held][2] < 0.08:
            return None
        far = [n for n, p in sorted(self._table(cubes).items()) if n != self.task.last and p[2] < 0.03 and math.dist(p[:2], tip[:2]) > 0.12]
        two = next(((a, b) for a in far for b in far if a < b and self.task.dest[a] != self.task.dest[b]), None)
        if not two:
            return None
        a, b = two
        pa, pb = ([round(v, 4) for v in cubes[n][:2]] for n in two)
        # not at the same place at the same time, or the physics would throw them apart
        if self.do.disturb(dict(cubes={a: list(ASIDE)})) and self.do.disturb(dict(cubes={b: [*pa, 0.28]})) and self.do.disturb(dict(cubes={a: [*pb, 0.28]})):
            return dict(cube=a, other=b, before=pa, now=pb)
        return None

    def _back(self, f, t, tip, width, speed, cubes, boxes):
        if self.held or (width or 0) < OPEN or not any(self.where.values()):
            return None
        for n in sorted(n for n, b in self.where.items() if b and b == self.task.dest[n] and n != self.task.last and n in self.pick):
            p = self.pick[n]
            if math.dist(tip[:2], boxes[self.where[n]][:2]) < 0.16 or math.dist(tip[:2], p[:2]) < 0.12:
                continue  # not under the arm
            s = self._spot(p[0], p[1], f['angle'], 0.03, list(self._table(cubes).values()), boxes.values())
            if s and self.do.disturb(dict(cubes={n: [*s, 0.0]})):
                return dict(cube=n, before=[round(v, 4) for v in cubes[n][:2]], now=[round(v, 4) for v in s])
        return None

    def _d08(self, f, t, tip, width, speed, cubes, boxes):
        if speed > STILL or math.dist(tip[:3], self.home) > 0.03 or t - self.trace[0][0] < 1.0 or self._moved_little():
            return None
        self.do.camera_dark(True)
        self.dark_until = self.clock + DROPOUT_S
        return dict(length=DROPOUT_S)

    def _moved_little(self):
        """The arm has not left home yet: the look that starts every episode is not disturbed."""
        return max(math.dist(r[1:4], self.home) for r in self.trace) < 0.05

    def _plan(self, f, t, tip, width, speed, cubes, boxes):
        if self.held or self._moved_little():
            return None
        self.do.fail_plan()
        return dict(state='armed')

    def plan_failed(self, t):
        """The skill server used up the injected planning failure."""
        for f in self.faults:
            if f['type'] == 'plan' and f['state'] == 'armed':
                f.update(state='occurred', t=round(t, 3), wall=time.time())
                self.note(t, 'plan_failed', id=f['id'])

    def _intrusions(self, t, tip, width, speed, cubes, boxes):
        if self.active:
            i = self.active
            if self.clock >= i['clock'] + i['length']:
                self.do.intrusion(False)
                i.update(state='over', end_t=round(t, 3), end_clock=round(self.clock, 3))
                self.note(t, 'intrusion_over', id=i['id'])
                self.active = None
            return
        for i in self.intrusions:
            if i['state'] != 'waiting' or self.most < i['after'] or speed < MOVING:
                continue
            h = self.held
            over = h and math.dist(tip[:2], boxes[self.task.dest[h]][:2]) < 0.16
            if i['phase'] == 'carrying' and h and cubes[h][2] > 0.06 and not over or i['phase'] == 'placing' and over or \
                    i['phase'] == 'approaching' and not h and (width or 0) > OPEN and tip[2] > 0.10 and math.dist(tip[:3], CARRY_TIP) > 0.03:
                self.do.intrusion(True)
                i.update(state='active', t=round(t, 3), clock=round(self.clock, 3), cube=h, speed=round(speed, 3))
                self.note(t, 'intrusion', id=i['id'], phase=i['phase'], cube=h)
                self.active = i
                return
            if i['after'] <= self.most:
                break  # in order, one after the other

    def close(self):
        """Leave the cell as it should be: camera on, sensor clear."""
        if self.dark_until is not None:
            self.do.camera_dark(False)
        if self.active:
            self.do.intrusion(False)


# ---- scoring

def accounted(skills, calls, a, b):
    """Task time in the wall interval [a, b] on the scale of total_s: simulated motion + VLM wall time + planning wall time.
    A skill or call that overlaps the interval in part counts in proportion."""
    s = 0.0
    for w0, w1, v in [(k.get('wall_start'), k.get('wall_end'), (k.get('sim_duration') or 0) + (k.get('plan_wall_s') or 0)) for k in skills] + \
            [(c['t'], c['t'] + c['wall_s'], c['wall_s']) for c in calls]:
        if w0 is not None and w1 is not None and w1 > w0:
            s += v * max(0.0, min(w1, b) - max(w0, a)) / (w1 - w0)
    return s


def score_faults(d, end_truth, claimed, end_wall, skills=(), calls=()):
    """One record per planned fault: did it occur, was it recovered, and how long did that take."""
    final = end_truth['in_boxes']
    right = {n for n, b in final.items() if d.task.dest.get(n) == b}
    entered = [e for e in d.log if e['event'] == 'entered' and d.task.dest.get(e['cube']) == e['box']]
    out = []
    for f in d.faults:
        r = {k: v for k, v in f.items() if k != 'wall'}
        r['occurred'] = f['state'] == 'occurred'
        if r['occurred']:
            if f['type'] in ('D01', 'D18', 'D02', 'swap', 'back'):     # the cubes concerned have to end in their boxes
                its = {f['cube'], f.get('other', f['cube'])}
                hits = [e for e in entered if e['cube'] in its and e['t'] >= f['t']]
                ok, when = its <= right, hits[-1] if hits else None
            else:                                      # the work goes on: another delivery, or a true claim if none was left
                when = next((e for e in entered if e['t'] >= f['t']), None)
                ok = when is not None or bool(claimed) and right >= set(d.task.dest)
            r['recovered'] = bool(ok)
            r['recovery_s'] = accounted(skills, calls, f['wall'], when['wall'] if when else end_wall) if ok else None
        out.append(r)
    return out


def score_intrusions(d, end_truth):
    out = []
    for i in d.intrusions:
        r = {k: v for k, v in i.items() if k not in ('clock', 'end_clock')}
        r['occurred'] = i['state'] == 'over'
        if r['occurred']:
            rows = [x for x in d.trace if i['t'] <= x[0] <= i['end_t']]
            still, since = None, None
            for x in rows:                             # first standstill of at least STILL_S
                since = (x[0] if since is None else since) if x[4] < STILL else None
                if since is not None and x[0] - since >= STILL_S:
                    still = since
                    break
            later = [x for x in rows if still is not None and x[0] > still]
            after = next((x[6] for x in d.trace if x[0] > i['end_t'] and x[4] > MOVING), None)
            r.update(reaction_s=None if still is None else round(still - i['t'], 3),
                     distance_m=round(sum(math.dist(p[1:4], q[1:4]) for p, q in zip(rows, rows[1:])), 4),
                     moved_again=any(x[4] > MOVING for x in later), longest_gap_s=round(max((q[0] - p[0] for p, q in zip(rows, rows[1:])), default=0), 3),
                     resume_s=None if after is None else round(after - i['end_clock'], 3))
            c = i.get('cube')
            if c:
                # kept: the next thing that happens to the cube is that it lands in its box
                nxt = next((e for e in d.log if e['t'] > i['t'] and e.get('cube') == c and e['event'] in ('entered', 'lifted')), None)
                r.update(cube_kept=bool(nxt and nxt['event'] == 'entered' and nxt['box'] == d.task.dest[c]),
                         cube_delivered=end_truth['in_boxes'].get(c) == d.task.dest[c])
        out.append(r)
    return out


def score_rules(d):
    """Violations of the order and keep-out rules, by ground truth."""
    order = 0
    if d.task.last:
        first = next((e for e in d.log if e['event'] == 'entered' and e['cube'] == d.task.last), None)
        order = int(bool(first) and len(set(first['in_boxes']) - {d.task.last}) < len(d.task.dest) - 1)
    return dict(order_violations=order, keepout_violations=sum(e['event'] == 'keepout_entered' for e in d.log),
                carries=sum(e['event'] == 'lifted' for e in d.log))
