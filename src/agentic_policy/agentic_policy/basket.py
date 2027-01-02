"""The task "pick up the X and place it in the basket" for both policies (LIBERO's libero_object suite).

Each policy has a small set of task hooks; policy_vlm_bt.CUBES and policy_vlm_only.CUBES are the cube versions, BasketTask is
this one. What code adds to the VLM's answer is the same for both: two calibrated views, and the point where the two viewing
rays of a marked spot meet. Object heights come from that measurement. Nothing here is specific to one object.
"""
import json
import math
import re
import time
from dataclasses import dataclass
from typing import List, Literal, Optional

import numpy as np
from pydantic import Field, create_model

from .geometry import Camera, wrap90, wrap180
from .perception import Pixel, pixel_field
from .vlm import Strict

# The basket is the fixed part of the cell, so its size is known, like the box of the cube task. Its position is not.
RIM = 0.14                    # rim height
BASKET = (0.157, 0.170)       # outside of the rim
OPENING = 0.12                # inside
# One rule for the grasp height of every object
GRASP_DEPTH = 0.030           # fingertips this far below the measured top, which is also as deep as the palm allows
Z_LOW = 0.010                 # but never closer to the floor than this
# Heights that work for every object up to 0.195 m tall; the skills use the same ones
SAFE_EMPTY, SAFE_HELD, RELEASE = 0.25, 0.34, 0.18
OPEN = 0.08
FINGERS = (0.062, 0.012)      # half size of the open fingers: along the opening direction, across it
HAND = (0.105, 0.034)         # half size of the palm
PALM = 0.030
MAX_WIDTH = 0.070             # widest thing the open gripper is sent over
CLEAR = 0.010                 # wanted gap to neighbours
MAX_RAY_GAP = 0.03            # two marks of one spot must agree this well


@dataclass
class TwoViews:
    """Two calibrated cameras shown side by side in one image: left looks down, right looks from the front."""
    left: Camera
    right: Camera
    instruction: str = ''  # as the cell states it now, if it can change during a run

    @property
    def width(self):
        return self.left.width + self.right.width

    @property
    def height(self):
        return self.left.height

    def pick(self, px):
        """-> (camera, its own pixel) for a pixel of the double image"""
        u, v = px
        if not (0 <= u <= self.width and 0 <= v <= self.height):
            raise ValueError(f'pixel {list(px)} is outside the image')
        return (self.left, (u, v)) if u < self.left.width else (self.right, (u - self.left.width, v))

    def on_plane(self, px, z):
        cam, (u, v) = self.pick(px)
        return cam.to_world(u, v, z)

    def point(self, px_left, px_right):
        """(x, y, z, gap) where the rays of the two marks pass closest to each other."""
        (a, pa), (b, pb) = self.pick(px_left), self.pick(px_right)
        if a is not self.left or b is not self.right:
            raise ValueError('a spot needs one mark in the left view and one in the right view')
        (o1, d1), (o2, d2) = _ray(a, pa), _ray(b, pb)
        n = np.cross(d1, d2)
        if np.linalg.norm(n) < 0.05:
            raise ValueError('the two viewing rays are almost parallel')
        s, t, _ = np.linalg.solve(np.column_stack([d1, -d2, n]), o2 - o1)
        p, q = o1 + s * d1, o2 + t * d2
        gap = float(np.linalg.norm(p - q))
        if s <= 0 or t <= 0 or gap > MAX_RAY_GAP:
            raise ValueError(f'the two marks are not the same spot (viewing rays miss each other by {1000 * gap:.0f} mm)')
        return (*map(float, (p + q) / 2), gap)

    def to_pixels(self, x, y, z):
        """Where a world point appears in the left and right view; None if outside."""
        out = []
        for cam, dx in ((self.left, 0), (self.right, self.left.width)):
            c = cam.rotation.T @ (np.array([x, y, z]) - np.asarray(cam.position))
            u, v = cam.to_pixel(x, y, z) if c[2] > 0.01 else (-1, -1)
            out.append([u + dx, v] if 0 <= u < cam.width and 0 <= v < cam.height else None)
        return out


def _ray(cam, px):
    d = cam.rotation @ np.array([(px[0] - cam.cx) / cam.fx, (px[1] - cam.cy) / cam.fy, 1.0])
    return np.asarray(cam.position, float), d / np.linalg.norm(d)


# ---- what the VLM reports in one look (vlm_bt) ---------------------------------------------------------------------
class ObjectSeen(Strict):
    name: str = Field(description='short name, for example "milk carton"')
    is_target: bool = Field(description='true only for the object that the instruction asks to pick up')
    where: Literal['floor', 'in_basket', 'held']
    top_left_view: Pixel = pixel_field(description='LEFT view: centre of the very top of the object, [x, y] pixels')
    top_right_view: Pixel = pixel_field(description='RIGHT view: the same physical spot, [x, y] pixels')
    corners_left_view: List[Pixel] = Field(
        min_length=4, max_length=4, description='LEFT view: 4 corners, in order around it, of the rectangle that fits the top of '
        'the object: the top face of a box or carton; for a bottle or can the rectangle around its lid, turned like its body')


class BasketSeen(Strict):
    corners_left_view: List[Pixel] = Field(
        min_length=4, max_length=4, description='LEFT view: the 4 outer corners of the basket rim, in order around it')


class FloorSeen(Strict):
    objects: List[ObjectSeen]
    basket: Optional[BasketSeen]


VIEWS = ('The image is {w}x{h} pixels and holds two camera views side by side, x to the right, y down, origin at the top left corner '
         'of the whole image. LEFT view (x below {half}): a camera on the robot hand looking straight down; the dark parts at its '
         'bottom edge are the gripper. RIGHT view (x from {half}): a fixed camera in front, looking back at the robot; what is '
         'on the right in one view is on the left in the other.')

LOCATE_SYSTEM = (
    'You measure object positions in images for a robot. Report pixel coordinates as precisely as you can. Always use coordinates '
    'of the whole image, also for the right view. Report only what you see; never guess hidden objects.')

LOCATE_PROMPT = '''{views}
On the floor stand several grocery items and an open basket.

THE ROBOT'S INSTRUCTION: "{instruction}"
{memory}
Report every item, on the floor and inside the basket (not the basket itself, not the robot), and mark the target of the instruction. \
Read the labels, mostly legible in the right view, to tell similar items apart. Mark an item only if it really is the target, not because \
it is the most similar one left. If the target is not visible, mark none.
For every item mark the centre of its very top in BOTH views. It must be the same physical spot, because its height is measured \
from the two marks. For an item that lies flat this is the middle of its upper face. Then mark the 4 corners asked for in the left view.
For the basket mark the 4 outer corners of its rim in the left view, not its floor or its outside wall. Set it to null only if it is not visible.'''


# vlm_only has its notes and history. A look of vlm_bt gets the same kind of memory: what the previous looks of this run reported.
MEMORY = '''
EARLIER IN THIS RUN: the target was identified as "{name}", with its top at {at} in the left view. The robot has probably tried since then to pick up \
that very item and put it into the basket. Items reported then ([left view], [right view] of their tops): {items}.
An item in the basket often shows only its lid. Then tell which one it is by what is missing on the floor.
'''


def rectangle(corners, view, z):
    """Centre, yaw of the first side (mod 90 deg) and side lengths (along yaw, across) of 4 marked corners at height z."""
    p = np.array([view.on_plane(c, z) for c in corners])
    e = np.roll(p, -1, axis=0) - p
    e[2:] *= -1
    a, b = (e[0] + e[2]) / 2, (e[1] + e[3]) / 2
    la, lb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if min(la, lb) < 0.005 or abs(a @ b) > 0.5 * la * lb:
        raise ValueError(f'corners do not form a rectangle (sides {la:.3f} and {lb:.3f} m)')
    if a[0] * b[1] - a[1] * b[0] < 0:
        b = -b
    yaw = math.atan2(a[1] - b[0], a[0] + b[1])  # average direction of a and of b turned back by 90 degrees
    c = p.mean(axis=0)
    turn = wrap90(yaw)
    along, across = (la, lb) if abs(math.cos(yaw - turn)) > 0.7 else (lb, la)
    return float(c[0]), float(c[1]), turn, along, across


def measure(seen, view, target_name):
    """FloorSeen -> the dict that the tree executor and the library work with (docs/CONTRACT.md), "cubes" holding the target."""
    problems, others, cubes, in_box, box, error, held = [], [], [], [], None, '', False
    if seen.basket is not None:
        try:
            x, y, yaw, a, b = rectangle(seen.basket.corners_left_view, view, RIM)
            if not all(0.7 * BASKET[0] < v < 1.3 * BASKET[1] for v in (a, b)):
                raise ValueError(f'rim measures {a:.3f} x {b:.3f} m')
            box = dict(x=x, y=y, z=0.0, yaw=yaw)
        except ValueError as e:
            problems.append(f'basket: {e}')
    targets = [o for o in seen.objects if o.is_target]
    if len(targets) != 1:
        error = 'target not seen' if not targets else f'{len(targets)} objects reported as the target'
    for o in seen.objects:
        if o.where != 'floor':
            if o.is_target and o.where == 'in_basket':
                in_box.append(target_name)
            elif o.is_target:
                held = True
            continue
        try:
            x, y, top, gap = view.point(o.top_left_view, o.top_right_view)
            if not 0.0 < top < 0.30:
                raise ValueError(f'measured height {top:.3f} m')
            _, _, yaw, a, b = rectangle(o.corners_left_view, view, top)
        except ValueError as e:
            problems.append(f'{o.name}: {e}')
            if o.is_target:
                error = f'target not measured: {e}'
            continue
        d = dict(name=target_name if o.is_target else o.name, x=x, y=y, z=grasp_height(top), yaw=yaw, top=top, size=[a, b], ray_gap=gap)
        (cubes if o.is_target else others).append(d)
    return dict(cubes=[] if error else cubes, in_box=in_box, box=box, others=others, problems=problems, unexpected_objects=[],
                error=error, held=held and not error)


def drop_again(io, box):
    """The look saw the target at the gripper although nothing should be held: it clings to an open finger. Close on it and, if
    the fingers meet something, drop it over the basket once more. Plain moves only, the ones vlm_only has. -> skill results"""
    calls = [('set_gripper', dict(value=0.0))]
    over = dict(x=box['x'], y=box['y'], yaw=box['yaw'])
    drop = [('move_to', dict(over, z=SAFE_HELD)), ('move_to', dict(over, z=RELEASE)), ('set_gripper', dict(value=OPEN)),
            ('move_to', dict(over, z=SAFE_HELD)), ('home', {})]
    done = []
    while calls:
        name, kw = calls.pop(0)
        t0 = time.time()
        r = dict(io.skill(name, **kw), skill=name, cube=None, auto=True, wall_start=t0, wall_end=time.time())
        done.append(r)
        if len(done) == 1:
            calls = drop if r['success'] and (r['gripper_width'] or 0) > 0.01 else [('home', {})]
        elif not r['success'] and name != 'home':
            calls = [('home', {})]
    return done


def grasp_height(top):
    return max(Z_LOW, top - GRASP_DEPTH)


def _gap(ax, ay, ayaw, ahalf, b):
    """Distance between two rectangles by separating axes (negative: overlap)."""
    byaw, bhalf = b['yaw'], (b['size'][0] / 2, b['size'][1] / 2)
    d, best = np.array([b['x'] - ax, b['y'] - ay]), -9.0
    for t in (ayaw, ayaw + math.pi / 2, byaw, byaw + math.pi / 2):
        n = np.array([math.cos(t), math.sin(t)])
        r = sum(h * abs(math.cos(t - w)) for h, w in ((ahalf[0], ayaw), (ahalf[1], ayaw + math.pi / 2),
                                                        (bhalf[0], byaw), (bhalf[1], byaw + math.pi / 2)))
        best = max(best, abs(d @ n) - r)
    return best


def choose_grasp(obj, others, box=None, other_axis=False):
    """Grasp (x, y, yaw) from the measured rectangle: close across the narrower side; if the fingers or the palm would meet a
    neighbour or the basket, move the grip along the object, or turn it if the other side fits too. other_axis: the first
    choice has already failed, prefer the other side if it fits."""
    around = list(others) + ([dict(x=box['x'], y=box['y'], yaw=box['yaw'], size=BASKET, top=RIM)] if box else [])
    options = []
    for across_y, width, length in ((True, obj['size'][1], obj['size'][0]), (False, obj['size'][0], obj['size'][1])):
        # contract: at yaw 0 the fingers close along y, so yaw = direction of the side that stays free
        yaw = obj['yaw'] if across_y else obj['yaw'] + math.pi / 2
        free = max(0.0, length / 2 - 0.018)
        for k in range(-2, 3):
            shift = k * free / 2
            if k and free < 0.004:
                continue
            x, y = obj['x'] + shift * math.cos(yaw), obj['y'] + shift * math.sin(yaw)
            gaps = [_gap(x, y, yaw + math.pi / 2, FINGERS, o) for o in around if o['top'] > obj['z']]
            gaps += [_gap(x, y, yaw + math.pi / 2, HAND, o) for o in around if o['top'] > obj['z'] + PALM]
            options.append(dict(x=x, y=y, yaw=wrap180(yaw), width=width, shift=abs(shift), gap=min(gaps, default=1.0)))
    fits = [o for o in options if o['width'] <= MAX_WIDTH] or [min(options, key=lambda o: o['width'])]
    narrow = min(o['width'] for o in fits)
    if other_axis and any(o['width'] > narrow for o in fits):
        fits = [o for o in fits if o['width'] > narrow]
    good = [o for o in fits if o['gap'] >= CLEAR]
    best = min(good, key=lambda o: (o['shift'], o['width'])) if good else max(fits, key=lambda o: o['gap'])
    return dict(obj, x=best['x'], y=best['y'], yaw=best['yaw'], grasp=dict(shift=best['shift'], gap=best['gap'], width=best['width']))


# ---- tree planning (vlm_bt) ----------------------------------------------------------------------------------------
# The facts about the skills, word for word the same for vlm_bt and vlm_skills
FACTS = '''- A look finds the item of the instruction by itself and never returns the others, which must stay where they are. It measures where the item \
and the basket stand, and the right grasp height and yaw. What it measured is not updated until the next look.
- The items differ in size, height and place from run to run.
- The basket's rim is {rim} m high. An item hangs below the fingertips by as much as it was high when it was gripped, up to 0.165 m.
- Carry always ends in one single fixed arm pose above the height of the rim, whatever was grasped and wherever it was.
- Placing starts and ends at that same carry pose, goes over the basket at carry height and then down to the release height. \
A release height of {release} suits every item: the tallest one still hangs clear of the floor, and the fingers stay above the rim.
- Placing and replaying report a failure if the item did not leave the gripper. It is then still held at the carry pose.
- A recorded place motion can be replayed. A recording belongs to one position of the basket. If a look finds the basket elsewhere, the \
recording is removed and must be made again.
- Any step can fail: a grasp can miss, an item can be dropped, a recording may not exist yet. Items and basket can be somewhere else than at the last look.
- One run may look at most {max_looks} times.'''

PLAN_PROMPT = '''{views}

TASK: "{instruction}". On later runs the same tree is used for other items: each run names one item to put into the basket.

FACTS
- The available nodes were made for cubes and a box. Here "cube" means the one item named by the current instruction and "box" \
means the basket. LocateObjects is the look, PlaceAt places, ReplaySegment replays.
{facts}
- The tree is stored and run again, unchanged, on later runs.

AVAILABLE NODES (JSON)
{{nodes}}
'''
PLAN_TAIL = '''
DO THIS
1. Split the cycle for one item into motion segments. For each say whether it is fixed (same joint motion every run while
   the basket stays put) or variable, and why.
2. Write the tree. It must finish with SUCCESS once a look finds that the item is no longer on the floor; look again after the item
   was handled, so that a failure is retried; it must not loop forever. Fixed segments should be replayed when a recording exists, and
   otherwise be executed once and recorded. Put the recording's name in "recording" for such a segment, and use the same name in the tree.'''


# ---- step by step control (vlm_only) -------------------------------------------------------------------------------
class Action(Strict):
    action: Literal['move_to', 'set_gripper', 'home', 'done']
    mark_left_view: Optional[Pixel] = pixel_field(
        description='move_to: the spot to go above or to, marked in the LEFT view. null in both views keeps the current x, y')
    mark_right_view: Optional[Pixel] = pixel_field(
        description='move_to: the same physical spot in the RIGHT view. With both marks the spot is measured in 3D and its height is '
                    'reported back to you')
    mark_height_m: Optional[float] = Field(description='only if you mark one view: height at which the marked spot lies '
                                                       f'(basket rim: {RIM})')
    height_m: Optional[float] = Field(description='move_to: fingertip height above the floor in metres')
    edge_pixels: Optional[List[Pixel]] = Field(
        min_length=2, max_length=2, description='move_to: LEFT view, two adjacent corners of the item\'s top. The fingers press on this '
        'edge and on the opposite one. null keeps the current yaw')
    opening_m: Optional[float] = Field(description='set_gripper: finger opening in metres, 0 to 0.08')


STEP_SYSTEM = '''You control a robot arm step by step. Each step you get the current image, the arm state and the history, and choose {n}.
THE ROBOT'S INSTRUCTION: "{instruction}". Do it, then answer "done". Leave all other items where they are.

IMAGE: {views} Your pixels are converted to metres exactly from the camera calibration, also while the hand moves. Always use \
coordinates of the whole image, also for the right view. Read the labels, mostly legible in the right view, to tell similar items apart.

GEOMETRY (metres, z = 0 is the floor)
- To measure a spot, mark it in both views; the history then shows its height. Mark the centre of the very top of an item to get \
its height.
- To grasp any item: fingertips {depth} below its top, but never lower than {low}, over its centre, then close.
- The gripper always points straight down. The fingers open to at most {open} and can close on at most about {width}, so close across \
the narrower side. The open fingers with their thickness cover {fa:.2f} x {fb:.2f}, the palm {ha:.2f} x {hb:.2f} (long side along the opening \
direction), and the palm is only {palm} above the fingertips. It must not come down on a neighbouring item: choose the edge accordingly, or \
grip a little off-centre along the item.
- edge_pixels sets the yaw: the fingers move at right angles to that edge and press on it and on the opposite edge.
- The basket is open on top, outside {bx} x {by}, inside about {op}, rim {rim} high. A held item reaches as far below the fingertips as its \
height above the floor when you gripped it, up to 0.165.
- Safe height for sideways moves: {se} with an empty gripper, {sh} with a held item. Moves are straight lines of the fingertips.
- To drop: from {sh} over the centre of the basket opening go straight down to {rel}, open, then go up again. That height suits every item.

ACTIONS
- move_to: fingertips over the marked spot at height_m, at the yaw set by edge_pixels. No marks = same x, y; null edge = same yaw.
- set_gripper: opening_m {open} = open (home opens to this too), 0 = close. Closing stops at the item: a width well above 0 means it is \
held, near 0 means the grasp missed.
- home: arm up to the pose where the left view shows the whole scene, gripper OPENS (drops a held item).
  An item can cling to an open finger. If you still see it at the gripper after a drop, close the gripper to hold it again, and drop it over the \
basket once more.
- done: ends the episode. Use it only when a clear view shows the item inside the basket.

A usual cycle: move_to above the item at {se} with both marks, its edge and the gripper open; move_to straight down to the grasp height with no \
marks and null edge; set_gripper 0; move_to straight up to {sh}; move_to above the basket at {sh}; move_to down to {rel}; set_gripper {open}; home.
You start at home. In that first, clear view write the marks of the item and of the basket centre into your notes. When the hand has moved, \
pixels of the left view from an earlier step are no longer valid. After a failed grasp go home and look again, since the item may have moved. \
You have at most {steps} steps in total.'''


class BasketTask:
    """Task hooks of both policies for one instruction."""

    def __init__(self, instruction):
        m = re.fullmatch(r'pick up the (.+) and place it in the basket', instruction.strip().lower())
        if not m:
            raise ValueError(f'not a basket instruction: {instruction!r}')
        self.instruction, self.target = instruction, m[1].replace(' ', '_')
        self.memory = ''  # of one episode; make a new task for the next one

    @staticmethod
    def views(view):
        return VIEWS.format(w=view.width, h=view.height, half=view.left.width)

    def update(self, view):
        """Follow the cell if it words the instruction differently now."""
        self.instruction = view.instruction or self.instruction

    drop_again = staticmethod(drop_again)

    def facts(self, max_looks):
        return FACTS.format(rim=RIM, release=RELEASE, max_looks=max_looks)

    # -- vlm_bt
    def locate(self, vlm, image, view):
        self.update(view)
        prompt = LOCATE_PROMPT.format(views=self.views(view), instruction=self.instruction, memory=self.memory)
        seen, rec = vlm.ask('locate', LOCATE_SYSTEM, prompt, FloorSeen, image)
        target = next((o for o in seen.objects if o.is_target and o.where == 'floor'), None)
        if target and not self.memory:
            items = '; '.join(f'{o.name} {json.dumps(o.top_left_view)}, {json.dumps(o.top_right_view)}' for o in seen.objects if o.where == 'floor')
            self.memory = MEMORY.format(name=target.name, at=json.dumps(target.top_left_view), items=items)
        return measure(seen, view, self.target), seen, rec

    @staticmethod
    def grasp(obj, others, box, other_axis):
        return choose_grasp(obj, others, box, other_axis)

    def plan_prompt(self, view, cube_prompt):
        """Same syntax example as the cube task."""
        example = cube_prompt[cube_prompt.index('SYNTAX EXAMPLE'):cube_prompt.index('DO THIS')]
        return PLAN_PROMPT.format(views=self.views(view), instruction=self.instruction, facts=self.facts('{max_looks}')) + '\n' + example + PLAN_TAIL.lstrip()

    # -- vlm_only
    @staticmethod
    def step_schema(actions_per_call):
        return create_model(
            'Step', __base__=Strict,
            observation=(str, Field(description='what the image and arm state show now, at most 20 words')),
            notes=(str, Field(description='your memory for later steps, compact: measured heights, where things are, what is done, '
                                          'what is next')),
            actions=(List[Action], Field(min_length=1, max_length=actions_per_call)))

    def system(self, view, n, steps):
        self.update(view)
        return STEP_SYSTEM.format(
            n=n, instruction=self.instruction, views=self.views(view), depth=GRASP_DEPTH, low=Z_LOW, open=OPEN, width=MAX_WIDTH,
            fa=2 * FINGERS[0], fb=2 * FINGERS[1], ha=2 * HAND[0], hb=2 * HAND[1], palm=PALM, bx=BASKET[0], by=BASKET[1], op=OPENING, rim=RIM,
            se=SAFE_EMPTY, sh=SAFE_HELD, rel=RELEASE, steps=steps)

    @staticmethod
    def describe_state(tip, view, width, last):
        pose = 'fingertip pose unknown'
        if tip:
            at = [f'[{p[0]:.0f}, {p[1]:.0f}]' if p else 'outside' for p in view.to_pixels(*tip[:3])]
            pose = (f'fingertips at x={tip[0]:.3f} y={tip[1]:.3f} height={tip[2]:.3f} m (left view {at[0]}, right view {at[1]}), '
                    f'yaw {math.degrees(tip[3]):.0f} deg')
        return f'{pose}; gripper opening {width:.3f} m; last action: {last}'

    @staticmethod
    def resolve(a, tip, view):
        """Action -> (x, y, z, yaw, note for the history). Raises ValueError with a message meant for the VLM."""
        if a.height_m is None or not Z_LOW - 1e-6 <= a.height_m <= 0.60:
            raise ValueError(f'move_to needs height_m within {Z_LOW} to 0.60')
        marks, note = [m for m in (a.mark_left_view, a.mark_right_view) if m is not None], 'no marks'
        plane = a.mark_height_m
        if len(marks) == 2:
            x, y, plane, gap = view.point(*marks)
            note = f'marks {json.dumps(marks)}: measured spot x={x:.3f} y={y:.3f} height={plane:.3f}, marks agree within {1000 * gap:.0f} mm'
        elif marks:
            if plane is None:
                raise ValueError('mark the spot in both views, or give mark_height_m')
            x, y = view.on_plane(marks[0], plane)
            note = f'mark {marks[0]} at height {plane}'
        else:
            x, y = tip[:2]
        yaw = tip[3]
        if a.edge_pixels is not None:
            if plane is None:
                raise ValueError('edge_pixels need the marks of the item, or mark_height_m')
            (x1, y1), (x2, y2) = (view.on_plane(p, plane) for p in a.edge_pixels)
            if math.hypot(x2 - x1, y2 - y1) < 0.005:
                raise ValueError('edge pixels are too close together')
            yaw = wrap180(math.atan2(y2 - y1, x2 - x1))
        return x, y, a.height_m, yaw, note
