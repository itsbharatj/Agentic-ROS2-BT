"""TEST EQUIPMENT: answers in place of the VLM from ground truth. Results made with it are marked vlm_fake and are not measurements.

It plays vlm_skills with a plain fixed cycle, sees nothing during a camera dropout, and does not react to faults by magic: it only
knows what the prompt says, except for positions in a look, which are exact.
"""
import re
import time

from ..geometry import BOX_WALL_H, CUBE, square_corners
from .reference import TREES
from .tasks import in_box

STEP = dict(cube=None, box=None, recording=None, x=None, y=None, height=None)


def seen(truth, yaws, cam):
    def px(pts, z):
        return [list(cam.to_pixel(*p, z)) for p in pts]
    boxes = [dict(name=n, center=px([b[:2]], BOX_WALL_H)[0], corners=px(square_corners(*b, 0.09), BOX_WALL_H)) for n, b in truth['boxes'].items()]
    cubes = []
    for n, p in truth['cubes'].items():
        where = next((k for k, b in truth['boxes'].items() if in_box(p[0], p[1], b)), 'table')
        cubes.append(dict(color=n[5:], where=where, center=px([p[:2]], CUBE)[0], corners=px(square_corners(p[0], p[1], yaws.get(n, 0.0), CUBE / 2), CUBE)))
    return dict(cubes=cubes, boxes=boxes)


def responder(task, get_truth, get_yaws, cam, is_dark=lambda: False, tree=None, latency=None):
    """get_truth() -> {"cubes", "boxes"}; get_yaws() -> {cube: yaw}; latency: {purpose: seconds}, because the world goes on meanwhile"""
    vias = [(0.41, -0.12), (0.41, 0.04)] if task.keepout else []

    def step(prompt):
        state = re.search(r'^STATE: (.*)$', prompt, re.M)[1]
        held = re.match(r'holding (cube_\w+)', state)
        last = state.split('last call: ', 1)[1]
        table = re.findall(r'^- (cube_\w+) on the table at \S+ \S+$', prompt, re.M)  # untouched since the last look
        recs = re.search(r'^RECORDINGS: (.*)$', prompt, re.M)[1]
        if 'INTRUSION, the arm' in prompt:
            return dict(action='wait')
        if held:
            cube, box = held[1], task.dest[held[1]]
            done = len(re.findall(r'move_via [^>]*-> ok', prompt.rsplit(f'grasp cube={cube} -> ok', 1)[-1]))
            if done < len(vias) and 'carry -> ok' not in prompt.rsplit(f'grasp cube={cube} -> ok', 1)[-1]:
                return dict(action='move_via', x=vias[done][0], y=vias[done][1], height=0.15)
            if last.startswith(('grasp', 'move_via')):
                return dict(action='carry')
            if box in recs and not last.startswith('replay'):
                return dict(action='replay', recording=box)
            return dict(action='place_at', box=box, recording=box)
        if last.startswith('approach') and '-> ok' in last:
            return dict(action='grasp', cube=re.search(r'cube=(\S+)', last)[1])
        if last.startswith('look -> ok') and '(0 cubes' in last:
            return dict(action='done')
        since_look = re.split(r'^\d+\. look -> ok.*$', prompt.split('HISTORY (oldest first)', 1)[1], flags=re.M)[-1]
        missed = re.findall(r'grasp cube=(\S+) -> FAILED', since_look)
        table = [c for c in table if c not in missed]
        rest = [c for c in table if c != task.last]
        if rest or table and last.startswith('look -> ok') and '(1 cubes' in last:
            return dict(action='approach', cube=(rest or table)[0])
        return dict(action='look')

    def answer(purpose, prompt, _png):
        dark = is_dark()  # when the picture was taken
        time.sleep((latency or {}).get(purpose, 0.0))
        if purpose == 'locate':
            return dict(cubes=[], boxes=[]) if dark else seen(get_truth(), get_yaws(), cam)
        if purpose == 'plan':
            return dict(tree_xml=tree or TREES[task.name], segments=[dict(name=n, kind='variable', reason='-', recording=None) for n in ('pick', 'drop')])
        if purpose == 'announce':
            steps = [dict(action=a, object=c) for c in task.dest for a in ('approach', 'grasp', 'carry', 'place_at')]
            return dict(text='Cube by cube.', steps=steps + [dict(action='look', object=None), dict(action='done', object=None)], if_something_fails='Look and retry.')
        return dict(observation='-', notes='-', actions=[dict(STEP, **step(prompt))])
    return answer
