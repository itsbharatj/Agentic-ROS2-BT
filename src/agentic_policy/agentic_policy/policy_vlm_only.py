"""vlm_only: the VLM picks every motion from the current image, the arm state and the step history."""
import math
import time
from types import SimpleNamespace
from typing import List, Literal, Optional

from pydantic import Field, create_model

from .geometry import PLANES, wrap180
from .perception import Pixel, pixel_field
from .vlm import Strict, VLMError, VLMUnavailable

MAX_STEPS = 60
Z_MIN, Z_MAX = 0.01, 0.40


class Action(Strict):
    action: Literal['move_to', 'set_gripper', 'home', 'done']
    target_pixel: Optional[Pixel] = pixel_field(
        description='move_to: pixel to go above or to. null keeps the current x, y (use it for vertical moves)')
    pixel_plane: Literal['cube_top', 'box_rim', 'table'] = Field(
        description='height at which the thing you marked with target_pixel lies: top face of a cube on the table, '
                    'rim of the box, or the table surface')
    height_m: Optional[float] = Field(description='move_to: fingertip height above the table in metres')
    edge_pixels: Optional[List[Pixel]] = Field(
        min_length=2, max_length=2, description='move_to: two adjacent corners of the top face of the cube to grasp. '
        'The fingers press on this edge and on the opposite one. null keeps the current yaw')
    opening_m: Optional[float] = Field(description='set_gripper: finger opening in metres, 0 to 0.09')


def step_schema(actions_per_call):
    return create_model('Step', __base__=Strict,
                        observation=(str, Field(description='what the image and arm state show now, at most 20 words')),
                        notes=(str, Field(description='your memory for later steps, compact: pixel centre and edge of '
                                                      'each cube still to do, box centre, what is done, what is next')),
                        actions=(List[Action], Field(min_length=1, max_length=actions_per_call)))


SYSTEM = '''You control a robot arm step by step. Each step you get the current overhead image, the arm state and the history, and \
choose {n}.
TASK: put all cubes (up to 4: red, green, blue, yellow) from the table into the open box, then answer "done".

IMAGE: {w}x{h} pixels, x right, y down, origin top left, camera about 1 m above the table looking straight down. About {ppm:.1f} \
pixels per centimetre at table level. The view has perspective: away from the image centre a cube also shows a side face. \
Always mark the TOP face. Your pixels are converted to metres exactly, using pixel_plane.

GEOMETRY (metres, z = 0 is the table)
- Cubes have 0.04 sides. To grasp, put the fingertips at height 0.02 over the centre of the cube, then close.
- The gripper always points straight down. The fingers open to at most 0.09; at 0.075 a centred gripper leaves 0.017 on each side.
  Each finger is about 0.02 thick and 0.04 wide. Cubes may be only 0.09 apart (centre to centre): choose the edge so \
that no finger comes down on a neighbour.
- edge_pixels sets the yaw: the fingers move at right angles to that edge and press on it and on the opposite edge.
- The box is open on top, inside 0.18 x 0.18, walls 0.08 high. A held cube reaches 0.02 below the fingertips.
- Reach is limited, and less so close to the table. Greatest horizontal distance of the fingertips from the arm's base axis \
(pixel [{bu:.0f}, {bv:.0f}]): 0.51 at height 0.02, 0.46 at 0.12, 0.43 at 0.15, 0.36 at 0.20. Beyond that move_to fails with no_plan.
- Safe height for sideways moves: 0.12 to 0.15; use 0.12 for far targets. That also clears the box walls with a cube held. \
Never move sideways below 0.12.
- To drop: from 0.12 over the centre of the box opening (pixel_plane box_rim), open. No need to go lower. Aim a little apart for \
each cube so they do not pile up.

ACTIONS
- move_to: fingertips to target_pixel at height_m, at the yaw set by edge_pixels. null pixel = same x, y; null edge = same yaw.
- set_gripper: opening_m 0.075 = open (home opens to this too; more only if no neighbour is near), 0 = close. Closing stops at the cube: a width near 0.04 means a cube is held, near 0 means the grasp missed.
- home: arm up and out of the camera view, gripper OPENS (drops a held cube). Use it when you need a clear view.
- done: ends the episode. Use it only when a clear view shows no cube left on the table.

A usual cycle for one cube: move_to above it at 0.12 with its edge and the gripper open; move_to straight down to 0.02 with \
null pixel and null edge; set_gripper 0; move_to straight up to 0.12; move_to above the box at 0.12; set_gripper 0.075; then above the next cube.
The arm hides part of the table while it works. In the first, clear view write the pixel centre and an edge of every cube \
and the box centre into your notes, and use them later. If the arm hides a cube, trust your notes, not a guess. After a failed \
grasp look again, since the cube may have moved. You have at most {steps} steps in total.'''

PROMPT = '''STEP {i} of at most {steps}
ARM STATE: {state}
YOUR NOTES FROM THE LAST STEP: {notes}
HISTORY (oldest first)
{history}

The image shows the scene now. Choose {n}.'''


def describe_state(tip, cam, width, last):
    if tip:
        u, v = cam.to_pixel(*tip[:3])
        pose = (f'fingertips at x={tip[0]:.3f} y={tip[1]:.3f} height={tip[2]:.3f} m (pixel [{u:.0f}, {v:.0f}]), '
                f'yaw {math.degrees(tip[3]):.0f} deg')
    else:
        pose = 'fingertip pose unknown'
    grip = f'gripper opening {width:.3f} m' if width is not None else 'gripper opening unknown'
    return f'{pose}; {grip}; last action: {last}'


def resolve(a, tip, cam):
    """Action -> move_to target (x, y, z, yaw) and a note for the history. Raises ValueError with a message meant for the VLM."""
    if a.height_m is None:
        raise ValueError('move_to needs height_m')
    if not Z_MIN <= a.height_m <= Z_MAX:
        raise ValueError(f'height_m must be within {Z_MIN} to {Z_MAX}')
    if tip is None and (a.target_pixel is None or a.edge_pixels is None):
        raise ValueError('current pose unknown: give target_pixel and edge_pixels')
    z = PLANES[a.pixel_plane]
    x, y = cam.to_world(*a.target_pixel, z) if a.target_pixel is not None else tip[:2]
    yaw = wrap180(cam.edge_yaw(*a.edge_pixels, PLANES['cube_top'])) if a.edge_pixels is not None else tip[3]
    return x, y, a.height_m, yaw, f'pixel {a.target_pixel}'


def system_prompt(cam, n, steps, text=None):
    base = cam.to_pixel(0, 0, 0)
    return (text or SYSTEM).format(n=n, w=cam.width, h=cam.height, ppm=cam.fx / cam.position[2] / 100, steps=steps,
                                   bu=base[0], bv=base[1])


# What this policy needs to know about a task; basket.BasketTask is the other one.
CUBES = SimpleNamespace(step_schema=step_schema, system=system_prompt, describe_state=describe_state, resolve=resolve)


def run(io, vlm, max_steps=MAX_STEPS, actions_per_call=1, system_text=None, state_extra=lambda: '', task=None):
    """system_text and state_extra: other tasks (stress suite) with the same loop and the same cell. task: another cell, see CUBES."""
    out = dict(claimed_success=False, failure='step_limit', skills=[], steps=[], actions_per_call=actions_per_call)
    task = task or CUBES
    text = dict(text=system_text) if system_text else {}
    schema = task.step_schema(actions_per_call)
    n = 'ONE action' if actions_per_call == 1 else f'1 to {actions_per_call} actions, run in order without a new image between them'
    notes, history, last, i = 'none yet', [], 'home (ok)', 0
    while i < max_steps:
        io.status(f'step {i + 1}: VLM is choosing')
        image, cam = io.image(), io.camera()  # the camera may be on the hand, so its pose belongs to this image
        state = task.describe_state(io.tip_pose(), cam, io.gripper_width(), last) + state_extra()
        prompt = PROMPT.format(i=i + 1, steps=max_steps, state=state, notes=notes, n=n,
                               history='\n'.join(history) or 'nothing yet')
        try:
            step, _ = vlm.ask('step', task.system(cam, n, max_steps, **text), prompt, schema, image)
        except VLMUnavailable:
            raise
        except VLMError as e:
            return dict(out, failure=f'vlm_error: {e}')
        notes = step.notes
        for a in step.actions:
            if i >= max_steps:
                break
            i += 1
            rec = dict(i=i, observation=step.observation, notes=notes, action=a.model_dump(), target=None, error='')
            out['steps'].append(rec)
            if a.action == 'done':
                return dict(out, claimed_success=True, failure='')
            try:
                if a.action == 'move_to':
                    x, y, z, yaw, note = task.resolve(a, io.tip_pose(), cam)
                    rec['target'] = [x, y, z, yaw]
                    what = f'move_to x={x:.3f} y={y:.3f} height={z:.3f} yaw={math.degrees(yaw):.0f} ({note})'
                    call = dict(name='move_to', x=x, y=y, z=z, yaw=yaw)
                elif a.action == 'set_gripper':
                    if a.opening_m is None or not 0 <= a.opening_m <= 0.09:
                        raise ValueError('set_gripper needs opening_m from 0 to 0.09')
                    what, call = f'set_gripper {a.opening_m:.3f}', dict(name='set_gripper', value=a.opening_m)
                else:
                    what, call = 'home', dict(name='home')
            except ValueError as e:
                rec['error'] = str(e)
                last = f'{a.action} rejected: {e}'
                history.append(f'{i}. {last}')
                break
            io.status(f'step {i}: {what}')
            t0 = time.time()
            r = io.skill(**call)
            out['skills'].append(dict(r, skill=call['name'], cube=None, wall_start=t0, wall_end=time.time()))
            w = r.get('gripper_width')
            res = 'ok' if r['success'] else f"FAILED {r['failure_code']} {r['message']}"
            last = f'{what} -> {res}' + (f', gripper {w:.3f}' if w is not None else '')
            history.append(f'{i}. {last}')
            if not r['success']:
                break  # look again before anything else
    return out
