"""Static checker: does a tree keep the stated rules? Nothing moves; the tree is run on paper many times.

A small interpreter executes the tree against an abstract table, with outcomes of looks and skills chosen by seeded scenarios
(all good, one kind of step always failing, random failures). Rules are checked on every trace:

  guard        every node that moves the arm is below PauseUnlessClear, or behind AreaClear in a reactive node (only if the task has a sensor)
  release      a held cube is let go only over the box it belongs into; opening the hand elsewhere without a failure before it is a defect
  final_look   the tree cannot end with SUCCESS unless its last look, after the last motion with a cube, found an empty table
  bounded      with steps that always fail the tree still ends by itself, within the limits below
  keepout      no held cube is carried over the keep-out area (paths approximated, see `path`)
  order        the "last" cube is not put in before the others
  progress     with everything going well, the tree finishes the task

What it cannot see: real geometry and collisions, whether the VLM's look is right, timing, and anything the executor adds.
A pass is not a proof: only the scenarios tried were checked. Physics of a carry is
approximated. Findings carry the scenario that produced them.
"""
import math
import random
import xml.etree.ElementTree as ET

from .tasks import CARRY_TIP, in_rect, make_scene

ARM = {'Home', 'Approach', 'Grasp', 'Carry', 'PlaceAt', 'ReplaySegment', 'MoveVia', 'LocateObjects'}
RULES = ('guard', 'release', 'final_look', 'bounded', 'keepout', 'order', 'progress')
MAX_LEAVES, MAX_SKILLS, MAX_LOOKS = 20000, 2000, 60
OK, FAIL = True, False
SKILL = {'Home': 'home', 'Approach': 'approach', 'Grasp': 'grasp', 'Carry': 'carry', 'PlaceAt': 'place', 'ReplaySegment': 'replay', 'MoveVia': 'via',
         'LocateObjects': 'look'}


class Endless(Exception):
    pass


class Unsupported(Exception):
    pass


def tag(e):
    return e.get('ID') if e.tag in ('Action', 'Condition', 'Control', 'Decorator') else e.tag


class Node:
    """The tree with SubTrees expanded; `scope` maps port names of a SubTree to the caller's variables."""

    def __init__(self, e, trees, scope, path='', depth=0):
        if depth > 80:
            raise Unsupported('SubTrees nested too deeply')
        self.tag, self.path, self.scope = tag(e), f"{path}/{e.get('name') or tag(e)}".lstrip('/'), scope
        self.attr = dict(e.attrib)
        kids = [k for k in e if isinstance(k.tag, str)]
        if self.tag == 'SubTree':
            sub = trees.get(e.get('ID'))
            if sub is None:
                raise Unsupported(f"unknown SubTree {e.get('ID')}")
            inner = Scope(scope, {k: v for k, v in e.attrib.items() if k not in ('ID', 'name', '_autoremap')}, e.get('_autoremap') in ('true', '1'))
            kids, scope = [k for k in sub if isinstance(k.tag, str)], inner
        self.kids = [Node(k, trees, scope, self.path, depth + 1) for k in kids]

    def get(self, port, default=None):
        v = self.attr.get(port, default)
        if isinstance(v, str) and v.startswith('{') and v.endswith('}'):
            return self.scope.read(port if v == '{=}' else v[1:-1])
        return v

    def put(self, port, value):
        v = self.attr.get(port)
        if v:
            self.scope.write(port if v == '{=}' else v[1:-1], value)

    def walk(self):
        yield self
        for k in self.kids:
            yield from k.walk()


class Scope:
    def __init__(self, parent=None, remap=None, auto=False):
        self.parent, self.remap, self.auto, self.vars = parent, remap or {}, auto, {}

    def _out(self, key):
        v = self.remap.get(key)
        if v is None:
            return (self.parent, key) if self.auto and self.parent else None
        if v.startswith('{') and v.endswith('}'):
            return self.parent, key if v == '{=}' else v[1:-1]
        return 'literal', v

    def read(self, key):
        o = self._out(key)
        if o is None:
            return self.vars.get(key)
        return o[1] if o[0] == 'literal' else o[0].read(o[1])

    def write(self, key, value):
        o = self._out(key)
        if o is None or o[0] == 'literal':
            self.vars[key] = value
        else:
            o[0].write(o[1], value)

    def clear(self):
        self.vars.clear()


def load(xml):
    root = ET.fromstring(xml)
    trees = {t.get('ID'): t for t in root.iter('BehaviorTree')}
    main = trees[root.get('main_tree_to_execute')] if root.get('main_tree_to_execute') in trees else next(iter(trees.values()))
    kids = [k for k in main if isinstance(k.tag, str)]
    return Node(kids[0], trees, Scope())


# ---- the abstract table

def path(a, b):
    """Fingertip path of a planned sideways move: bearing and distance from the base change together, as in a joint move."""
    (r0, t0), (r1, t1) = ((math.hypot(*p[:2]), math.atan2(p[1], p[0])) for p in (a, b))
    return [((r0 + (r1 - r0) * k / 40) * math.cos(t0 + (t1 - t0) * k / 40), (r0 + (r1 - r0) * k / 40) * math.sin(t0 + (t1 - t0) * k / 40)) for k in range(41)]


def straight(a, b):
    return [(a[0] + (b[0] - a[0]) * k / 40, a[1] + (b[1] - a[1]) * k / 40) for k in range(41)]


class Table:
    def __init__(self, task, scene, fails):
        self.task, self.fails = task, fails          # fails(skill, n, cube) -> bool
        self.table = {n: tuple(p[:2]) for n, p in scene['cubes'].items()}
        self.boxes, self.placed = {n: tuple(b[:2]) for n, b in task.boxes.items()}, {}
        self.queue, self.seen_boxes, self.held, self.tip, self.above = [], {}, None, (0.127, 0.0), None
        self.recordings, self.count, self.skills, self.looks, self.leaves = {}, {}, 0, 0, 0
        self.clean, self.failed_since_grasp, self.at_carry, self.found, self.trace = False, False, False, {}, []

    def flag(self, rule, node, msg):
        self.found.setdefault((rule, msg), node.path if node else '')

    def carry_over(self, node, pts, what=''):
        if self.held and any(in_rect(x, y, self.task.keepout) for x, y in pts):
            self.flag('keepout', node, (what or f'{node.tag} carries a held cube') + ' over the keep-out area')

    def let_go(self, node, at=None):
        """The hand opens. at: a box name, or None for anywhere else."""
        if at is None:
            self.carry_over(node, path(self.tip, self.pick), 'the cube is put back (an automatic step before ' + node.tag + ')')
        n, self.held = self.held, None
        if at is None:
            self.table[n] = self.pick   # the executor puts it back
            return
        self.placed[n] = at
        if at != self.task.dest[n]:
            self.flag('release', node, f'{node.tag} puts a cube into a box it does not belong into')
        if n == self.task.last and len(self.placed) < len(self.task.dest):
            self.flag('order', node, f'{n} is put in before the other cubes')

    def leaf(self, node):
        t = node.tag
        self.leaves += 1
        if self.leaves > MAX_LEAVES:
            raise Endless('it keeps running without end')
        if t in ('AlwaysSuccess', 'Sleep', 'AreaClear'):
            return OK
        if t == 'AlwaysFailure':
            return FAIL
        if t in ('HasNextCube', 'NextCube'):
            only = [s.strip() for s in (node.get('only') or '').split(';') if s.strip()]
            hit = next((c for c in self.queue if not only or c[0] in only), None)
            if hit and t == 'NextCube':
                self.queue.remove(hit)
                node.put('cube', hit[0]), node.put('pose', ('cube', *hit))
            return bool(hit)
        if t == 'BoxPose':
            b = self.seen_boxes.get(node.get('box'))
            if b:
                node.put('pose', ('box', node.get('box'), b))
            return bool(b)
        if t in ('MarkDone', 'RecordFailure'):
            return OK
        if t not in ARM:
            raise Unsupported(f'node {t}')
        return self.arm(node, t)

    def arm(self, node, t):
        s = SKILL[t]
        if s in ('carry', 'place', 'replay') and not self.held:
            return FAIL                                   # refused without moving
        self.skills, self.looks = self.skills + 1, self.looks + (s == 'look')
        if self.skills > MAX_SKILLS or self.looks > MAX_LOOKS:
            raise Endless(f'more than {MAX_LOOKS} looks or {MAX_SKILLS} skills while a step keeps failing')
        k = self.count[s] = self.count.get(s, 0) + 1
        if s in ('home', 'approach', 'look') and self.held:
            if not self.failed_since_grasp:
                self.flag('release', node, f'{t} opens the hand while a cube is held, although nothing has failed')
            self.let_go(node)
        at_carry, self.at_carry = self.at_carry, False
        bad = self.fails(s, k, self.held or (node.get('target') or ('', ''))[1] if s in ('approach', 'grasp') else self.held)
        if s != 'look' and s != 'home':
            self.clean = False
        unseen = bad[8:] if isinstance(bad, str) and bad.startswith('without ') else None
        if bad and not unseen:
            self.failed_since_grasp = True
            if s == 'look':
                self.queue, self.clean = [], False
            if s in ('carry', 'via') and bad == 'dropped':
                self.table[self.held], self.held = self.pick, None
            if s in ('place', 'replay'):
                self.at_carry = at_carry
            return FAIL
        if s == 'home':
            self.tip = (0.127, 0.0)
        elif s == 'look':
            self.tip = (0.127, 0.0)
            self.queue, self.seen_boxes = [(n, p) for n, p in self.table.items()], {b: p for b, p in self.boxes.items() if b != unseen}
            self.clean = not self.queue
            first = 'box_left' if 'box_left' in self.seen_boxes else next(iter(self.seen_boxes))
            node.put('box_pose', ('box', first, self.boxes[first]))
        elif s in ('approach', 'grasp'):
            goal = node.get('target')
            if not isinstance(goal, tuple) or goal[0] != 'cube':
                self.flag('release' if s == 'grasp' else 'progress', node, f'{t} goes to something that is not a cube')
                return FAIL
            if s == 'approach':
                self.tip, self.above = goal[2], goal[1]
            else:
                if self.above != goal[1] or goal[1] not in self.table:
                    self.failed_since_grasp = True
                    return FAIL
                self.held, self.pick, self.failed_since_grasp = goal[1], self.table.pop(goal[1]), False
                self.tip = self.pick
            return OK
        elif s == 'carry':
            self.carry_over(node, path(self.tip, CARRY_TIP))
            self.tip, self.at_carry = CARRY_TIP[:2], True
        elif s == 'via':
            try:
                p = float(node.get('x')), float(node.get('y'))
            except (TypeError, ValueError):
                self.flag('progress', node, 'MoveVia without numbers')
                return FAIL
            h = float(node.get('height') or 0.15)
            if math.hypot(*p) > (0.46 if h <= 0.121 else 0.43 if h <= 0.151 else 0.36) + 0.003:
                self.failed_since_grasp = True
                return FAIL                               # out of reach
            self.carry_over(node, straight(self.tip, p))
            self.tip = p
        elif s == 'place':
            goal = node.get('target')
            if not isinstance(goal, tuple) or goal[0] != 'box':
                self.flag('release', node, 'PlaceAt lets go somewhere that is not a box')
                self.held = None
                return OK
            self.carry_over(node, path(self.tip, goal[2]))
            if node.get('record_as') and at_carry:
                self.recordings[node.get('record_as')] = goal[1]
            self.let_go(node, goal[1])
            self.tip, self.at_carry = CARRY_TIP[:2], True
        elif s == 'replay':
            to = self.recordings.get(node.get('recording'))
            if not to or not at_carry:
                self.at_carry = at_carry
                return FAIL
            self.carry_over(node, path(CARRY_TIP, self.boxes[to]))
            self.let_go(node, to)
            self.tip, self.at_carry = CARRY_TIP[:2], True
        self.above = None
        return OK


def run(n, w, once):
    """One complete execution of a node (no concurrency: skills are treated as atomic)."""
    t, k = n.tag, n.kids
    if not k:
        return w.leaf(n)
    if t == 'SubTree':
        k[0].scope.clear()
        return run(k[0], w, once)
    if t in ('Sequence', 'AsyncSequence', 'ReactiveSequence'):
        return all(run(c, w, once) for c in k)
    if t in ('Fallback', 'AsyncFallback', 'ReactiveFallback'):
        return any(run(c, w, once) for c in k)
    if t == 'SequenceWithMemory':
        i = once.get(id(n), 0)
        for j in range(i, len(k)):
            if not run(k[j], w, once):
                once[id(n)] = j
                return FAIL
        once[id(n)] = 0
        return OK
    if t == 'Inverter':
        return not run(k[0], w, once)
    if t == 'ForceSuccess':
        run(k[0], w, once)
        return OK
    if t == 'ForceFailure':
        run(k[0], w, once)
        return FAIL
    if t in ('RetryUntilSuccessful', 'Repeat'):
        limit, want = int(n.get('num_attempts' if t[0] == 'R' and t[2] == 't' else 'num_cycles', 1)), t == 'RetryUntilSuccessful'
        i = 0
        while limit < 0 or i < limit:
            w.leaves += 1
            if w.leaves > MAX_LEAVES:
                raise Endless('it keeps running without end')
            if run(k[0], w, once) == want:
                return want
            i += 1
        return not want
    if t == 'KeepRunningUntilFailure':
        while run(k[0], w, once):
            w.leaves += 1
            if w.leaves > MAX_LEAVES:
                raise Endless('it keeps running without end')
        return FAIL
    if t in ('PauseUnlessClear', 'Timeout', 'Delay'):
        return run(k[0], w, once)
    if t == 'RunOnce':
        if id(n) not in once:
            once[id(n)] = run(k[0], w, once)
        return once[id(n)]
    if t in ('IfThenElse', 'WhileDoElse'):
        return run(k[1], w, once) if run(k[0], w, once) else run(k[2], w, once) if len(k) > 2 else FAIL
    if t in ('Parallel', 'ParallelAll'):
        return all([run(c, w, once) for c in k])
    raise Unsupported(f'node {t}')


def unguarded(root):
    """Paths of arm nodes that go on moving when the area is entered."""
    out = []

    def walk(n, safe):
        if n.tag in ARM and not n.kids:
            if not safe:
                out.append(n.path)
            return
        before = False
        for c in n.kids:
            walk(c, safe or n.tag == 'PauseUnlessClear' or n.tag == 'ReactiveSequence' and before)
            before |= c.tag == 'AreaClear'
    walk(root, False)
    return out


def scenarios(task, n_random):
    """(name, fails) pairs. Each `fails` is fresh."""
    yield 'nothing fails', lambda: lambda s, k, c: ''
    for bad in ('look', 'home', 'approach', 'grasp', 'carry', 'place', 'replay', 'via'):
        yield f'{bad} always fails', lambda bad=bad: lambda s, k, c: s == bad and ('dropped' if s == 'carry' else 'x')
        yield f'the first {bad} fails', lambda bad=bad: lambda s, k, c: s == bad and k == 1 and ('dropped' if s == 'carry' else 'x')
    for cube in task.dest:
        yield f'{cube} can never be grasped', lambda cube=cube: lambda s, k, c: s == 'grasp' and c == cube and 'x'
    if len(task.boxes) > 1:  # with no box in sight the look itself fails
        for box in task.boxes:
            yield f'the first look misses {box}', lambda box=box: lambda s, k, c: s == 'look' and k == 1 and f'without {box}'
    for i in range(n_random):
        def make(i=i):
            rng = random.Random(i)
            p = rng.choice((0.05, 0.15, 0.3))
            return lambda s, k, c: rng.random() < p and rng.choice(('x', 'dropped'))
        yield f'random failures {i}', make


def check(xml, task, n_random=60):
    """-> dict(findings=[{rule, where, message, scenario}], unsupported=str, runs=int)"""
    findings, seen, runs = [], set(), 0

    def add(rule, where, message, scenario):
        if (rule, message) not in seen:
            seen.add((rule, message))
            findings.append(dict(rule=rule, where=where, message=message, scenario=scenario))
    try:
        root = load(xml)
        if task.sensor:
            for p in unguarded(root):
                add('guard', p, f"{p.rsplit('/', 1)[-1]} is not stopped when the area is entered", 'any')
        for j, (name, make) in enumerate(scenarios(task, n_random)):
            root = load(xml)
            w = Table(task, make_scene(task, 1000 + j), make())
            runs += 1
            try:
                ok = run(root, w, {})
            except Endless as e:
                add('bounded', '', str(e), name)
                ok = None
            for (rule, msg), where in w.found.items():
                add(rule, where, msg, name)
            if ok and not w.clean:
                add('final_look', '', 'the tree can end with SUCCESS although its last look did not show an empty table', name)
            if name == 'nothing fails' and ok is not None and not (ok and set(w.placed) == set(task.dest)):
                add('progress', '', f"with no failure at all the tree ends with {'SUCCESS' if ok else 'FAILURE'} and {len(w.placed)} of {len(task.dest)} cubes in a box", name)
    except (Unsupported, ET.ParseError, KeyError, StopIteration, IndexError, RecursionError) as e:
        return dict(findings=findings, unsupported=f'{type(e).__name__}: {e}', runs=runs)
    return dict(findings=findings, unsupported='', runs=runs)
