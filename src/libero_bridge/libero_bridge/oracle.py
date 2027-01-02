"""TEST ONLY: answers in the VLM's place, made from ground truth, to exercise the whole chain without VLM calls."""
import math
import random

from agentic_policy.basket import RELEASE, RIM, SAFE_EMPTY, SAFE_HELD, choose_grasp, grasp_height
from agentic_policy.vlm import FakeVLM

TREE = '''<root BTCPP_format="4" main_tree_to_execute="M"><BehaviorTree ID="M"><RetryUntilSuccessful num_attempts="4"><Sequence>
<Home/><LocateObjects box_pose="{b}"/><Fallback><Inverter><HasNextCube/></Inverter><ForceFailure><Sequence>
<NextCube cube="{c}" pose="{p}"/><Approach target="{p}"/><Grasp target="{p}"/><Carry/>
<Fallback><ReplaySegment recording="drop"/><PlaceAt target="{b}" release_height="0.18" record_as="drop"/></Fallback><MarkDone cube="{c}"/>
</Sequence></ForceFailure></Fallback></Sequence></RetryUntilSuccessful></BehaviorTree></root>'''


def next_skill(prompt):
    """A sensible choice for vlm_skills from the text of its prompt."""
    state = prompt.split('STATE: ')[1].split('RECORDINGS')[0]
    look, last = prompt.split('LAST LOOK')[1].split('YOUR NOTES')[0], state.split('last call: ')[1]
    if 'the item is in the basket' in look:
        return 'done'
    if 'holding nothing' not in state:
        return 'place' if last.startswith(('carry -> ok', 'place')) else 'carry'
    if last.startswith('approach -> ok'):
        return 'grasp'
    return 'look' if 'since)' in look or 'FAILED' in last or 'not on the floor' in look else 'approach'


def oracle_client(noise):
    def make(log_dir, referee, scene):
        rng, todo = random.Random(scene['index']), []

        def jitter(p):
            return [p[0] + rng.uniform(-noise, noise), p[1] + rng.uniform(-noise, noise)]

        def marks(x, y, z):
            return tuple(p and jitter(p) for p in referee.io.camera().to_pixels(x, y, z))

        def corners(lo, hi, z):
            return [marks(x, y, z)[0] for x, y in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))]

        def act(action, **kw):
            return dict(dict.fromkeys(('mark_left_view', 'mark_right_view', 'mark_height_m', 'height_m', 'edge_pixels', 'opening_m')),
                        action=action, **kw)

        def answer(purpose, prompt, _png):
            if purpose == 'plan':
                return dict(tree_xml=TREE, segments=[dict(name='pick', kind='variable', reason='r', recording=None),
                                                     dict(name='drop', kind='fixed', reason='r', recording='drop')])
            if 'Choose ONE skill' in prompt:
                return dict(observation='oracle', notes='oracle', actions=[dict(action=next_skill(prompt), recording=None)])
            t = referee.truth()
            target, ext = next(iter(t['cubes'])), t['extents']

            def center(n):
                return [(a + b) / 2 for a, b in zip(*ext[n])]
            if purpose == 'locate':
                objs = []
                for n in ext:
                    if n == 'basket' or marks(*center(n))[0] is None or marks(*center(n))[1] is None:
                        continue
                    (lo, hi), c = ext[n], center(n)
                    left, right = marks(c[0], c[1], hi[2])
                    objs.append(dict(name=n, is_target=n == target, where='in_basket' if n in t['in_box'] else 'floor', top_left_view=left,
                                     top_right_view=right, corners_left_view=corners(lo, hi, hi[2])))
                return dict(objects=objs, basket=dict(corners_left_view=corners(*ext['basket'], RIM)))
            if t['in_box'] and not todo:
                todo.append(act('done'))
            if not todo:
                def rect(n):
                    lo, hi = ext[n]
                    return dict(x=center(n)[0], y=center(n)[1], z=grasp_height(hi[2]), yaw=0.0, top=hi[2], size=[hi[0] - lo[0], hi[1] - lo[1]])
                g = choose_grasp(rect(target), [rect(n) for n in ext if n not in (target, 'basket')], rect('basket'))
                left, right = marks(g['x'], g['y'], g['top'])
                e = [marks(g['x'] + s * math.cos(g['yaw']), g['y'] + s * math.sin(g['yaw']), g['top'])[0] for s in (-.03, .03)]
                todo.extend([act('move_to', mark_left_view=left, mark_right_view=right, height_m=SAFE_EMPTY, edge_pixels=e),
                             act('move_to', height_m=round(g['z'], 3)), act('set_gripper', opening_m=0.0), act('move_to', height_m=SAFE_HELD),
                             ('basket',), act('move_to', height_m=RELEASE), act('set_gripper', opening_m=0.08), act('home')])
            a = todo.pop(0)
            if a == ('basket',):  # the hand camera has moved, so mark the basket in the front view as it is now
                b = center('basket')
                a = act('move_to', mark_right_view=jitter(referee.io.camera().to_pixels(b[0], b[1], RIM)[1]), mark_height_m=RIM, height_m=SAFE_HELD)
            return dict(observation='oracle', notes='oracle', actions=[a])
        return FakeVLM(log_dir, answer)
    return make
