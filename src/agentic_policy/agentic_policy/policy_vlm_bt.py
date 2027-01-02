"""vlm_bt: the VLM writes the tree once per environment; the tree and its recordings are reused afterwards."""
import math
import threading
from types import SimpleNamespace

from . import planner

from .library import signature
from .metrics import skills_from_events
from .perception import locate
from .vlm import VLMError, VLMUnavailable

# Fingers slide along the axis perpendicular to yaw. Their pads sit this far from the grasp point when open.
FINGER_OFFSET = 0.0475  # half of the 0.075 opening plus half a finger
CLEAR = 0.06            # wanted distance from a finger to the centre of a neighbouring cube
BOX_CLEAR = 0.03        # wanted distance from a finger to the outside of the box
BOX_OUTER = 0.095       # half width of the box with its walls
SAME_PLACE = 0.015      # a cube seen again within this distance was not moved


def choose_yaw(cube, others, box=None, other_axis=False):
    """A cube can be gripped across either pair of faces. Turn 90 degrees only if a finger would come too close to a
    neighbour or to the box, or if other_axis asks for it because the first choice has already failed."""

    def margin(yaw):
        a = yaw + math.pi / 2
        tips = [(cube['x'] + s * FINGER_OFFSET * math.cos(a), cube['y'] + s * FINGER_OFFSET * math.sin(a)) for s in (1, -1)]
        m = [math.dist(t, (o['x'], o['y'])) - CLEAR for t in tips for o in others]
        if box:
            c, s = math.cos(box.get('yaw', 0.0)), math.sin(box.get('yaw', 0.0))
            for t in tips:
                dx, dy = t[0] - box['x'], t[1] - box['y']
                u, v = abs(c * dx + s * dy) - BOX_OUTER, abs(-s * dx + c * dy) - BOX_OUTER
                m.append((math.hypot(max(u, 0), max(v, 0)) if max(u, v) > 0 else max(u, v)) - BOX_CLEAR)
        return min(m, default=1.0)
    y0 = cube['yaw']
    y1 = y0 + math.pi / 2 if y0 < 0 else y0 - math.pi / 2
    first, second = (y0, y1) if margin(y0) >= 0 or margin(y0) >= margin(y1) else (y1, y0)
    return second if other_axis else first


# What this policy needs to know about a task; basket.BasketTask is the other one.
CUBES = SimpleNamespace(
    locate=locate, plan_prompt=lambda view, cube_prompt: cube_prompt,
    grasp=lambda cube, others, box, other_axis: dict(cube, yaw=choose_yaw(cube, others, box, other_axis=other_axis)))


class LocateService:
    """Backs /agent/locate during one episode."""

    def __init__(self, io, vlm, library, max_looks, task=None):
        self.task = task or CUBES
        self.io, self.vlm, self.library, self.max_looks = io, vlm, library, max_looks
        self.primed, self.looks, self.log, self.vlm_error = None, 0, [], ''
        self.skills = []  # what had to be moved for a look
        self.unavailable = None
        self.offered = {}  # cube -> [x, y, times offered there]; still there means the pick failed
        self.lock = threading.Lock()

    def look(self):
        found, _, _ = self.task.locate(self.vlm, self.io.image(), self.io.camera())
        self.looks += 1
        self.log.append(found)
        return found

    def handle(self):
        """-> (success, objects dict)"""
        with self.lock:
            if self.vlm_error:
                return False, dict(error=self.vlm_error)
            if self.primed is not None:  # the look that chose the tree; nothing has moved since
                found, self.primed = self.primed, None
            else:
                if self.looks >= self.max_looks:
                    return False, dict(error=f'look limit {self.max_looks} reached')
                self.io.status('looking')
                try:
                    found = self.look()
                    if found.get('held') and found['box'] and self.looks < self.max_looks:
                        self.io.status('the item clings to the gripper: dropping it again')
                        self.skills += self.task.drop_again(self.io, found['box'])
                        found = self.look()
                except VLMError as e:
                    if isinstance(e, VLMUnavailable):
                        self.unavailable = e
                    self.vlm_error = str(e)
                    return False, dict(error=self.vlm_error)
                if found['box'] is None:
                    return False, dict(error='no box seen', problems=found['problems'])
                if found.get('error') or found.get('held'):
                    return False, dict(error=found.get('error') or 'the item still clings to the gripper', problems=found['problems'])
                sig = signature(found['box'], found['unexpected_objects'])
                why = self.library.why_not_active(sig)
                if why:
                    found['invalidated'] = why
                    self.library.moved_mid_run(sig)
            cubes = []
            for c in found['cubes']:
                x, y, n = self.offered.get(c['name'], (c['x'], c['y'], 0))
                n = n if math.dist((x, y), (c['x'], c['y'])) < SAME_PLACE else 0
                self.offered[c['name']] = (c['x'], c['y'], n + 1)
                others = [o for o in found['cubes'] if o is not c] + found.get('others', [])
                cubes.append(self.task.grasp(c, others, found['box'], n % 2 == 1))
            return True, dict(cubes=cubes, box=found['box'], in_box=found['in_box'])


def run(io, vlm, library, max_looks=6, timeout_s=1800.0, task=None):
    """One episode. Returns the policy's part of the episode record. VLMUnavailable passes through."""
    out = dict(claimed_success=False, failure='', skills=[], events=[], new_environment=False, env_id=None, why='',
               plan_tries=[], segments=None, tree_xml=None)
    svc = LocateService(io, vlm, library, max_looks, task)
    try:
        io.status('looking')
        found = svc.look()
    except VLMUnavailable:
        raise
    except VLMError as e:
        return dict(out, failure=f'vlm_error: {e}')
    if found['box'] is None:
        return dict(out, failure='no box seen', looks=svc.log)
    if found.get('error'):
        return dict(out, failure=found['error'], looks=svc.log)
    sig = signature(found['box'], found['unexpected_objects'])
    env_id = library.find(sig)
    if env_id is None:
        out.update(new_environment=True, why=library.why_not_active(sig))
        io.status('planning the tree')
        try:
            plan, tries = planner.make_plan(vlm, io.image(), io.describe(), io.validate, max_looks,
                                            svc.task.plan_prompt(io.camera(), planner.PLAN_PROMPT))
        except planner.PlanningFailed as e:
            return dict(out, failure=f'planning_failed: {e}', looks=svc.log)
        out['plan_tries'] = tries
        env_id = library.add(sig, plan.tree_xml, dict(segments=[s.model_dump() for s in plan.segments]))
    library.activate(env_id)
    out.update(env_id=env_id, tree_xml=library.tree(env_id), segments=library.env(env_id)['plan'].get('segments'),
               recordings_before=library.recordings())
    svc.primed = found
    io.serve_locate(svc.handle)
    try:
        res = io.execute(out['tree_xml'], max_looks, timeout_s)
    finally:
        io.serve_locate(None)
    if svc.unavailable:
        raise svc.unavailable
    ok = bool(res['success'])
    library.finish_run(ok, counts=not svc.vlm_error)
    failure = '' if ok else (f'vlm_error: {svc.vlm_error}' if svc.vlm_error else f"{res['failure_code'] or 'tree_failed'}: {res.get('message', '')}".rstrip(': '))
    return dict(out, claimed_success=ok, failure=failure, events=res['events'], skills=skills_from_events(res['events']) + svc.skills,
                looks=svc.log, recordings_after=library.recordings(), env_id_after=library.active)
