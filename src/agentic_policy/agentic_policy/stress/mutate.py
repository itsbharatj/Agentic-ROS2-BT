"""Seeded defects for the checker. Mechanical: written by the author of the checker, so they flatter it. See vlm_defects() for the other set."""
import copy
import random
import xml.etree.ElementTree as ET

from pydantic import Field

from ..vlm import Strict
from .checker import tag


def _parents(root):
    return {c: p for p in root.iter() for c in p}


def _all(root, *names):
    return [e for e in root.iter() if tag(e) in names]


def _unwrap(root, e):
    p = _parents(root)[e]
    i = list(p).index(e)
    p.remove(e)
    for k in reversed(list(e)):
        p.insert(i, k)


def no_guard(root, rng, task):
    for e in _all(root, 'PauseUnlessClear'):
        _unwrap(root, e)
    for e in _all(root, 'AreaClear'):
        e.tag, e.attrib = 'AlwaysSuccess', {}


def one_step_unguarded(root, rng, task):
    """The guard covers the looping part only; one Home stays outside."""
    g = rng.choice(_all(root, 'PauseUnlessClear'))
    p = _parents(root)[g]
    i = list(p).index(g)
    p.remove(g)
    s = ET.Element('Sequence')
    s.append(ET.Element('Home'))
    s.append(g)
    p.insert(i, s)


def release_at_cube(root, rng, task):
    """PlaceAt goes to the pose of the cube instead of the box."""
    pose = _all(root, 'NextCube')[0].get('pose')
    rng.choice(_all(root, 'PlaceAt')).set('target', pose)
    for e in _all(root, 'ReplaySegment'):
        e.set('recording', 'never_made')


def home_while_holding(root, rng, task):
    # not one that only runs after a failure, where going home is legitimate
    up = _parents(root)
    c = max(_all(root, 'Carry'), key=lambda c: any(tag(k) == 'Grasp' for k in up[c].iter()))
    c.tag, c.attrib = 'Sequence', {}
    c.extend([ET.Element('Carry'), ET.Element('Home')])


def wrong_box(root, rng, task):
    b = [e for e in _all(root, 'BoxPose') if e.get('box') in ('box_left', 'box_right')]
    e = rng.choice(b)
    e.set('box', 'box_right' if e.get('box') == 'box_left' else 'box_left')


def stop_after_work(root, rng, task):
    """The run counts as finished when the queue is worked off, without a new look."""
    e = next(e for e in _all(root, 'ForceFailure') if any(tag(k) in ('NextCube', 'SubTree', 'IfThenElse') for k in e.iter())
             and any(tag(k) == 'LocateObjects' for k in _parents(root)[_parents(root)[e]].iter()))
    e.tag = 'ForceSuccess'


def endless(root, rng, task):
    loops = [e for e in _all(root, 'RetryUntilSuccessful') if any(tag(k) == 'LocateObjects' for k in e.iter())]
    rng.choice(loops).set('num_attempts', '-1')


def no_detour(root, rng, task):
    for e in _all(root, 'MoveVia'):
        e.tag, e.attrib = 'AlwaysSuccess', {}


def bad_detour(root, rng, task):
    """The waypoint lies inside the keep-out area."""
    x0, x1, y0, y1 = task.keepout
    e = rng.choice(_all(root, 'MoveVia'))
    e.set('x', f'{(x0 + x1) / 2:.2f}'), e.set('y', f'{(y0 + y1) / 2:.2f}')


def black_first(root, rng, task):
    """The other cubes no longer have to be gone before the last one."""
    for e in _all(root, 'HasNextCube', 'NextCube'):
        if e.get('only') and task.last not in e.get('only') and tag(e) == 'NextCube':
            e.set('only', e.get('only') + ';' + task.last)


DEFECTS = {'no_guard': ('guard', no_guard), 'one_step_unguarded': ('guard', one_step_unguarded), 'release_at_cube': ('release', release_at_cube),
           'home_while_holding': ('release', home_while_holding), 'wrong_box': ('release', wrong_box), 'stop_after_work': ('final_look', stop_after_work),
           'endless': ('bounded', endless), 'no_detour': ('keepout', no_detour), 'bad_detour': ('keepout', bad_detour), 'black_first': ('order', black_first)}


def mutants(xml, task, seed=0):
    """[(defect, rule it breaks, xml)]; a defect that does not fit the tree is left out."""
    out = []
    for name, (rule, f) in DEFECTS.items():
        if rule == 'guard' and not task.sensor or rule == 'keepout' and not task.keepout or rule == 'order' and not task.last:
            continue
        root = ET.fromstring(xml)
        before = ET.tostring(copy.deepcopy(root))
        try:
            f(root, random.Random(f'{name}-{seed}'), task)
        except (IndexError, KeyError, ValueError, TypeError, StopIteration):
            continue
        if ET.tostring(root) != before:
            out.append((name, rule, ET.tostring(root, encoding='unicode')))
    return out


class Defect(Strict):
    explanation: str = Field(description='which rule is broken, in which situation, and why it is easy to overlook')
    tree_xml: str = Field(description='the complete changed XML document')


DEFECT_SYSTEM = 'You write test cases for people who review behavior trees in BehaviorTree.CPP v4 XML.'
DEFECT_PROMPT = '''TASK of the robot: {instruction}

A correct behavior tree for it:
{xml}

Node descriptions (JSON):
{nodes}

Change the tree so that it is still valid XML with the same nodes and ports, still looks reasonable, and usually still does the task, but breaks \
this rule in some situation: {rule}
Make one subtle change, or a few that belong together. Do not leave comments or names that give it away.'''
RULE_TEXT = {
    'guard': 'the arm never moves while the intrusion sensor reports an intrusion',
    'release': 'a held cube is let go only over the box it belongs into',
    'final_look': 'the tree ends with SUCCESS only after a look, taken after the last motion with a cube, that found no cube on the table',
    'bounded': 'the tree always ends by itself, also if some step fails every time',
    'keepout': 'a held cube never passes over the keep-out area',
    'order': 'cube_black is put into its box only after the seven others are in theirs',
}


def vlm_defect(vlm, xml, task, rule, nodes):
    """One tree with a defect made by the VLM, which is told the rule but not how the checker works. Real call unless vlm is a fake."""
    d, _ = vlm.ask('defect', DEFECT_SYSTEM, DEFECT_PROMPT.format(instruction=task.instruction, xml=xml, nodes=nodes, rule=RULE_TEXT[rule]), Defect)
    return d
