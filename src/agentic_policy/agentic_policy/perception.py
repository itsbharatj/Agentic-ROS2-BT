"""Ask the VLM where things are (pixels only) and turn the answer into world poses."""
import math
from typing import List, Literal, Optional

import numpy as np
from pydantic import Field

from .geometry import BOX_INNER, CUBE, PLANES, wrap90
from .vlm import Strict

Pixel = List[float]


def pixel_field(**kw):
    return Field(min_length=2, max_length=2, **kw)


class CubeSeen(Strict):
    color: Literal['red', 'green', 'blue', 'yellow']
    where: Literal['table', 'in_box', 'held']
    center: Pixel = pixel_field(description='centre of the top face, [x, y] pixels')
    corners: List[Pixel] = Field(min_length=4, max_length=4,
                                 description='the 4 corners of the top face in order around it, [x, y] pixels')


class BoxSeen(Strict):
    center: Pixel = pixel_field(description='centre of the opening at the rim, [x, y] pixels')
    corners: List[Pixel] = Field(min_length=4, max_length=4,
                                 description='the 4 inner corners of the opening at rim height, in order, [x, y] pixels')


class SceneSeen(Strict):
    cubes: List[CubeSeen]
    box: Optional[BoxSeen]
    unexpected_objects: List[str] = Field(description='objects that are not a cube, the box, the table, the robot or its '
                                                      'enclosure; empty if none')


LOCATE_SYSTEM = (
    'You measure object positions in images for a robot. Report pixel coordinates as precisely as you can: x to the '
    'right, y down, origin at the top left corner of the image. Report only what you see; never guess hidden objects.')

LOCATE_PROMPT = (
    'Overhead camera image, {w}x{h} pixels, looking straight down at a table with up to 4 cubes (red, green, blue, '
    'yellow; at most one of each), one open box, and a robot arm base.\n'
    'The view has perspective: away from the image centre a cube also shows a darker side face. Mark only the TOP face '
    '(the brightest, square one): its centre and its 4 corners. For the box mark the inner edge of the rim '
    '(the opening), not the floor of the box.\n'
    'List every visible cube with where it is: on the table, in_box, or held by the gripper. Leave out cubes you '
    'cannot see. Set box to null only if no box is visible.')


def _quad(corners_px, cam, z, side):
    """World centre and yaw of a square seen as 4 pixels; raises if it is not plausibly that square."""
    p = np.array([cam.to_world(u, v, z) for u, v in corners_px])
    e = np.roll(p, -1, axis=0) - p
    lengths = np.linalg.norm(e, axis=1)
    if not (0.5 * side < lengths.mean() < 1.6 * side) or lengths.min() < 0.3 * side:
        raise ValueError(f'corners do not form a {side} m square (edges {np.round(lengths, 3).tolist()})')
    a = np.arctan2(e[:, 1], e[:, 0])
    yaw = math.atan2((lengths * np.sin(4 * a)).sum(), (lengths * np.cos(4 * a)).sum()) / 4
    c = p.mean(axis=0)
    return float(c[0]), float(c[1]), wrap90(yaw)


def to_world(seen, cam):
    """Project a SceneSeen. Returns {"cubes": [...], "in_box": [...], "box": {...}, "problems": [...]}."""
    problems, cubes, in_box, box = [], [], [], None
    if seen.box is not None:
        try:
            x, y, yaw = _quad(seen.box.corners, cam, PLANES['box_rim'], BOX_INNER)
            box = dict(x=x, y=y, z=0.0, yaw=yaw)
        except ValueError as e:
            problems.append(f'box: {e}')
    names = set()
    for c in seen.cubes:
        name = f'cube_{c.color}'
        if name in names:
            problems.append(f'{name}: reported twice, kept the first')
            continue
        names.add(name)
        if c.where != 'table':
            if c.where == 'in_box':
                in_box.append(name)
            continue
        try:
            x, y, yaw = _quad(c.corners, cam, PLANES['cube_top'], CUBE)
        except ValueError as e:  # the centre is still usable; the yaw is not
            problems.append(f'{name}: {e}')
            continue
        if box and _inside(x, y, box):
            in_box.append(name)
            problems.append(f'{name}: reported on the table but lies inside the box outline')
            continue
        cubes.append(dict(name=name, x=x, y=y, z=CUBE / 2, yaw=yaw))
    return dict(cubes=cubes, in_box=in_box, box=box, problems=problems)


def _inside(x, y, box):
    dx, dy = x - box['x'], y - box['y']
    c, s = math.cos(box['yaw']), math.sin(box['yaw'])
    return max(abs(c * dx + s * dy), abs(-s * dx + c * dy)) < BOX_INNER / 2


def locate(vlm, image, cam):
    """One look = one VLM call (more only if the output is invalid). Raises VLMError if it cannot be read."""
    h, w = image.shape[:2]
    seen, rec = vlm.ask('locate', LOCATE_SYSTEM, LOCATE_PROMPT.format(w=w, h=h), SceneSeen, image)
    out = to_world(seen, cam)
    out['unexpected_objects'] = seen.unexpected_objects
    return out, seen, rec
