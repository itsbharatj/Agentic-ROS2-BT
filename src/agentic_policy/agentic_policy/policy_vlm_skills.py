"""vlm_skills for the basket task: the VLM calls the tree's skills itself, one per call, and sees each result and the current image.

Between vlm_bt and vlm_only: same skills, look, grasp rule and facts as the tree, but no tree. The bookkeeping around a skill is the one
of the stress suite's vlm_skills (Session), so it does what the executor's leaves do.
"""
from typing import List, Literal, Optional

from pydantic import Field

from .basket import RELEASE
from .policy_vlm_bt import LocateService
from .stress.policy_skills import Session, what
from .vlm import Strict, VLMError, VLMUnavailable

MAX_STEPS, MAX_LOOKS = 40, 6


class Action(Strict):
    action: Literal['look', 'home', 'approach', 'grasp', 'carry', 'place', 'replay', 'done']
    recording: Optional[str] = Field(description='replay: recording to repeat. place: name to record the motion under, or null; else null')


class Step(Strict):
    observation: str = Field(description='what matters now, at most 20 words')
    notes: str = Field(description='your memory for later steps, compact')
    actions: List[Action] = Field(min_length=1, max_length=1)


SYSTEM = '''You control a robot arm by calling its skills, one at a time. After each call you see the result and choose the next one.
THE ROBOT'S INSTRUCTION: "{instruction}". Do it, then answer "done". Leave all other items where they are.

{views}

FACTS
{facts}

SKILLS (field "action")
- look: goes home if needed, then measures the item and the basket. One look was made at the start.
- home: arm up, out of the way; the left view then shows the whole scene.
- approach: opens the gripper and goes to 0.10 m above the item as last measured.
- grasp: goes straight down and closes (missed_grasp if nothing is held). Approach again before another try.
- carry: lifts the held item and goes to the carry pose (dropped if it is lost).
- place: goes over the basket as last measured, lets go at the release height, returns to the carry pose. Optional field "recording" records it.
- replay: repeats the recorded place motion of field "recording" (no_recording if there is none).
- done: ends the run. Use it only when a look or a clear view shows the item inside the basket.
home, look and approach open the gripper. If an item is still held, it is first put back where it was picked up.
You get the current image with every step. Skills use what the last look measured, not the image. At most {steps} skill calls.'''

PROMPT = '''STEP {i} of at most {steps}
STATE: {state}
RECORDINGS: {recordings}
LAST LOOK (before step {look}): {measured}
YOUR NOTES FROM THE LAST STEP: {notes}
HISTORY (oldest first)
{history}

The image shows the scene now. Choose ONE skill.'''


class _Looker:
    """The tree's look (LocateService), in the shape Session expects."""

    def __init__(self, service):
        self.s = service

    unavailable = property(lambda self: self.s.unavailable)

    def look(self):
        ok, d = self.s.handle()
        return ok, dict(d, boxes=dict(basket=d['box'])) if ok else d


class BasketSession(Session):
    release = RELEASE

    def _args(self, a):
        """Session's action, with the only item and the only box filled in."""
        item = self.objects['cubes'][0]['name'] if self.objects['cubes'] else None
        return a.model_copy(update=dict(cube=item, box='basket'))

    def run(self, a, i):
        a = a.model_copy(update=dict(action='place_at' if a.action == 'place' else a.action))
        return super().run(self._args(Full(**a.model_dump(), cube=None, box=None)), i)

    def do_look(self, rec, a, i):
        rec['cube'] = None
        n = len(self.looker.s.skills)
        super().do_look(rec, a, i)
        for r in self.looker.s.skills[n:]:  # the item clung to the gripper and was dropped again
            for k in ('sim_duration', 'plan_wall_s'):
                rec[k] = None if r[k] is None or rec[k] is None else rec[k] + r[k]
        rec['message'] = self.measured() if rec['success'] else rec['message']

    def measured(self):
        o, b = self.objects, self.objects['box']
        text = f"basket at x={b['x']:.3f} y={b['y']:.3f}; "
        if o['cubes']:
            c = o['cubes'][0]
            text += f"the item on the floor at x={c['x']:.3f} y={c['y']:.3f}, {c['top']:.3f} m tall"
        else:
            text += 'the item is in the basket' if o['in_box'] else 'the item is not on the floor'
        return text + ''.join(f' ({w})' for w in self.moved.values())


class Full(Action):
    action: str
    cube: Optional[str]
    box: Optional[str]


def run(io, vlm, library, task, max_steps=MAX_STEPS, max_looks=MAX_LOOKS):
    out = dict(claimed_success=False, failure='step_limit', skills=[], steps=[], actions_per_call=1, new_environment=False)
    svc = LocateService(io, vlm, library, max_looks, task)
    out['looks'] = svc.log
    try:
        io.status('looking')
        found = svc.look()
    except VLMUnavailable:
        raise
    except VLMError as e:
        return dict(out, failure=f'vlm_error: {e}')
    if found['box'] is None or found.get('error'):
        return dict(out, failure=found.get('error') or 'no box seen')
    from .library import signature
    sig = signature(found['box'], found['unexpected_objects'])  # only to keep recordings apart by basket position; no tree is stored
    library.activate(library.find(sig) or library.add(sig, '', dict(segments=[])))
    svc.primed = found
    looker = _Looker(svc)
    _, first = looker.look()
    s = BasketSession(io, task, looker, first)
    notes, history, last = 'none yet', [], 'nothing done yet'
    for i in range(1, max_steps + 1):
        io.status(f'step {i}: VLM is choosing')
        image, view = io.image(), io.camera()
        state = (f'holding {s.holding}' if s.holding else 'holding nothing') + f', gripper opening {io.gripper_width():.3f} m; arm ' + \
            f"{'at home' if s.homed else 'not at home'}; looks used {svc.looks} of {max_looks}; last call: {last}"
        prompt = PROMPT.format(i=i, steps=max_steps, state=state, recordings=', '.join(library.recordings()) or 'none', look=s.look_step + 1,
                               measured=s.measured(), notes=notes, history='\n'.join(history) or 'nothing yet')
        task.update(view)
        system = SYSTEM.format(instruction=task.instruction, views=task.views(view), facts=task.facts(max_looks), steps=max_steps)
        try:
            step, _ = vlm.ask('step', system, prompt, Step, image)
        except VLMUnavailable:
            raise
        except VLMError as e:
            return dict(out, failure=f'vlm_error: {e}')
        notes, a = step.notes, step.actions[0]
        rec = dict(i=i, observation=step.observation, notes=notes, action=a.model_dump(), target=None, error='')
        out['steps'].append(rec)
        if a.action == 'done':
            return dict(out, claimed_success=True, failure='')
        io.status(f'step {i}: {what(a)}')
        try:
            r = s.run(a, i)
        except ValueError as e:
            rec['error'] = str(e)
            last = f'{what(a)} -> rejected: {e}'
        else:
            out['skills'].append(r)
            last = f'{what(a)} -> ' + ('ok' if r['success'] else f"FAILED {r['failure_code']}") + (f" ({r['message']})" if r['message'] not in ('', 'ok') else '')
            if r.get('auto'):
                last += '; the held item was put back first'
        history.append(f'{i}. {last}')
    return out
