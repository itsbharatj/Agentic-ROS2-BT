"""One look = one VLM call, shared by vlm_bt (through /agent/locate) and vlm_skills. Same perception, same grip choice."""
import json
import math
import threading
from pathlib import Path
from typing import List, Literal

from pydantic import Field

from ..geometry import BOX_INNER, CUBE, PLANES
from ..perception import LOCATE_SYSTEM, Pixel, _quad, pixel_field
from ..policy_vlm_bt import SAME_PLACE, choose_yaw
from ..vlm import Strict, VLMError, VLMUnavailable
from .tasks import COLORS, in_box

BOX_TOL_M = 0.015


class CubeSeen(Strict):
    color: Literal[COLORS]
    where: Literal['table', 'box_left', 'box_right', 'held']
    center: Pixel = pixel_field(description='centre of the top face, [x, y] pixels')
    corners: List[Pixel] = Field(min_length=4, max_length=4, description='the 4 corners of the top face in order around it, [x, y] pixels')


class BoxSeen(Strict):
    name: Literal['box_left', 'box_right']
    center: Pixel = pixel_field(description='centre of the opening at the rim, [x, y] pixels')
    corners: List[Pixel] = Field(min_length=4, max_length=4, description='the 4 inner corners of the opening at rim height, in order, [x, y] pixels')


class SceneSeen(Strict):
    cubes: List[CubeSeen]
    boxes: List[BoxSeen]


PROMPT = (
    'Overhead camera image, {w}x{h} pixels, looking straight down at a table with cubes, {boxes}, and a robot arm base. At most one '
    'cube of each colour: {colors}.\n'
    'The view has perspective: away from the image centre a cube also shows a darker side face. Mark only the TOP face '
    '(the brightest, square one): its centre and its 4 corners. For a box mark the inner edge of the rim (the opening), not the '
    'floor of the box.\n'
    'List every visible cube with where it is: on the table, in a box, or held by the gripper. Leave out cubes and boxes you cannot see.')


def to_world(seen, cam):
    problems, cubes, in_boxes, boxes = [], [], {}, {}
    for b in seen.boxes:
        if b.name in boxes:
            problems.append(f'{b.name}: reported twice, kept the first')
            continue
        try:
            x, y, yaw = _quad(b.corners, cam, PLANES['box_rim'], BOX_INNER)
            boxes[b.name] = dict(x=x, y=y, z=0.0, yaw=yaw)
        except ValueError as e:
            problems.append(f'{b.name}: {e}')
    names = set()
    for c in seen.cubes:
        name = f'cube_{c.color}'
        if name in names:
            problems.append(f'{name}: reported twice, kept the first')
            continue
        names.add(name)
        if c.where != 'table':
            if c.where != 'held':
                in_boxes[name] = c.where
            continue
        try:
            x, y, yaw = _quad(c.corners, cam, PLANES['cube_top'], CUBE)
        except ValueError as e:
            problems.append(f'{name}: {e}')
            continue
        hit = next((n for n, b in boxes.items() if in_box(x, y, (b['x'], b['y'], b['yaw']))), None)
        if hit:
            in_boxes[name] = hit
            problems.append(f'{name}: reported on the table but lies inside the outline of {hit}')
        else:
            cubes.append(dict(name=name, x=x, y=y, z=CUBE / 2, yaw=yaw))
    return dict(cubes=cubes, in_boxes=in_boxes, boxes=boxes, problems=problems)


class Looker:
    def __init__(self, io, vlm, task, recordings_dir):
        self.io, self.vlm, self.task, self.rec_dir = io, vlm, task, Path(recordings_dir)
        self.looks, self.log, self.offered, self.primed = 0, [], {}, None
        self.unavailable, self.lock = None, threading.Lock()

    def prompt(self, w, h):
        boxes = 'two open boxes (box_left on the left, box_right on the right)' if len(self.task.boxes) > 1 else 'one open box (box_left)'
        return PROMPT.format(w=w, h=h, boxes=boxes, colors=', '.join(c[5:] for c in self.task.dest))

    def look(self):
        """-> (ok, objects for the executor and vlm_skills). A failed look costs a look."""
        with self.lock:
            if self.primed is not None:  # the look the episode started with; nothing has moved since
                got, self.primed = self.primed, None
                return got
            if self.looks >= self.task.max_looks:
                return False, dict(error=f'look limit {self.task.max_looks} reached')
            self.looks += 1
            self.io.status('looking')
            image, cam = self.io.image(), self.io.camera()
            try:
                seen, _ = self.vlm.ask('locate', LOCATE_SYSTEM, self.prompt(image.shape[1], image.shape[0]), SceneSeen, image)
            except VLMError as e:
                if isinstance(e, VLMUnavailable):
                    self.unavailable = e
                self.log.append(dict(error=str(e)))
                return False, dict(error=str(e))
            found = to_world(seen, cam)
            self.log.append(found)
            if not found['boxes']:
                return False, dict(error='no box seen', problems=found['problems'])
            found['deleted_recordings'] = self.drop_recordings(found['boxes'])
            cubes = []
            for c in found['cubes']:
                x, y, n = self.offered.get(c['name'], (c['x'], c['y'], 0))
                n = n if math.dist((x, y), (c['x'], c['y'])) < SAME_PLACE else 0
                self.offered[c['name']] = (c['x'], c['y'], n + 1)
                box = min(found['boxes'].values(), key=lambda b: math.dist((b['x'], b['y']), (c['x'], c['y'])))
                cubes.append(dict(c, yaw=choose_yaw(c, [o for o in found['cubes'] if o is not c], box, other_axis=n % 2 == 1)))
            first = found['boxes'].get('box_left') or next(iter(found['boxes'].values()))
            return True, dict(cubes=cubes, box=first, boxes=found['boxes'], in_box=sorted(found['in_boxes']), in_boxes=found['in_boxes'])

    def drop_recordings(self, boxes):
        """Delete recordings that release where a box used to be."""
        out = []
        for name, (x, y) in recordings(self.rec_dir).items():
            d = min(math.dist((x, y), (b['x'], b['y'])) for b in boxes.values())
            if BOX_TOL_M < d < 0.15:  # further away: the box of this recording was not seen, so nothing is known about it
                (self.rec_dir / f'{name}.json').unlink(missing_ok=True)
                out.append(name)
        return out


def recordings(rec_dir):
    """name -> release point"""
    out = {}
    for f in sorted(Path(rec_dir).glob('*.json')):
        try:
            b = json.loads(f.read_text())['env_signature']['box']
            out[f.stem] = (b[0], b[1])
        except (OSError, ValueError, KeyError, TypeError, IndexError):
            continue
    return out


def describe(objects, task):
    """The measurement as text, the same for the tree planner and vlm_skills."""
    def pos(o):
        return f"x={o['x']:.3f} y={o['y']:.3f}"
    lines = [f"- {c['name']} on the table at {pos(c)}" for c in objects['cubes']]
    lines += [f'- {n} seen in {b}' for n, b in sorted(objects['in_boxes'].items())]
    lines += [f'- {n} centre at {pos(b)}' for n, b in sorted(objects['boxes'].items())]
    seen = {c['name'] for c in objects['cubes']} | set(objects['in_boxes'])
    lines += [f'- {n}: not seen' for n in [*task.dest, *task.boxes] if n not in seen and n not in objects['boxes']]
    return '\n'.join(lines)
