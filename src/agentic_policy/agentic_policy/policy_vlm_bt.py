"""vlm_bt: the VLM writes the tree once per environment; the tree and its recordings are reused afterwards."""
import math
import threading

from . import planner

from .library import signature
from .metrics import skills_from_events
from .perception import locate
from .vlm import VLMError, VLMUnavailable

# Fingers slide along the axis perpendicular to yaw. Their pads sit this far from the grasp point when open.
FINGER_OFFSET = 0.0475  # half of the 0.075 opening plus half a finger
CLEAR = 0.06


def choose_yaw(cube, others):
    """A cube can be gripped across either pair of faces. Turn 90 degrees only if a finger would hit a neighbour."""

    def clearance(yaw):
        a = yaw + math.pi / 2
        tips = [(cube['x'] + s * FINGER_OFFSET * math.cos(a), cube['y'] + s * FINGER_OFFSET * math.sin(a)) for s in (1, -1)]
        return min((math.dist(t, (o['x'], o['y'])) for t in tips for o in others), default=1.0)
    y0 = cube['yaw']
    y1 = y0 + math.pi / 2 if y0 < 0 else y0 - math.pi / 2
    return y0 if clearance(y0) >= CLEAR or clearance(y0) >= clearance(y1) else y1


class LocateService:
    """Backs /agent/locate during one episode."""

    def __init__(self, io, vlm, library, max_looks):
        self.io, self.vlm, self.library, self.max_looks = io, vlm, library, max_looks
        self.primed, self.looks, self.log, self.vlm_error = None, 0, [], ''
        self.unavailable = None
        self.lock = threading.Lock()

    def look(self):
        found, _, _ = locate(self.vlm, self.io.image(), self.io.camera())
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
                except VLMError as e:
                    if isinstance(e, VLMUnavailable):
                        self.unavailable = e
                    self.vlm_error = str(e)
                    return False, dict(error=self.vlm_error)
                if found['box'] is None:
                    return False, dict(error='no box seen', problems=found['problems'])
                sig = signature(found['box'], found['unexpected_objects'])
                why = self.library.why_not_active(sig)
                if why:
                    found['invalidated'] = why
                    self.library.moved_mid_run(sig)
            cubes = [dict(c, yaw=choose_yaw(c, [o for o in found['cubes'] if o is not c])) for c in found['cubes']]
            return True, dict(cubes=cubes, box=found['box'], in_box=found['in_box'])


def run(io, vlm, library, max_looks=6, timeout_s=1800.0):
    """One episode. Returns the policy's part of the episode record. VLMUnavailable passes through."""
    out = dict(claimed_success=False, failure='', skills=[], events=[], new_environment=False, env_id=None, why='',
               plan_tries=[], segments=None, tree_xml=None)
    svc = LocateService(io, vlm, library, max_looks)
    try:
        io.status('looking')
        found = svc.look()
    except VLMUnavailable:
        raise
    except VLMError as e:
        return dict(out, failure=f'vlm_error: {e}')
    if found['box'] is None:
        return dict(out, failure='no box seen', looks=svc.log)
    sig = signature(found['box'], found['unexpected_objects'])
    env_id = library.find(sig)
    if env_id is None:
        out.update(new_environment=True, why=library.why_not_active(sig))
        io.status('planning the tree')
        try:
            plan, tries = planner.make_plan(vlm, io.image(), io.describe(), io.validate, max_looks)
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
    return dict(out, claimed_success=ok, failure=failure, events=res['events'], skills=skills_from_events(res['events']),
                looks=svc.log, recordings_after=library.recordings(), env_id_after=library.active)
