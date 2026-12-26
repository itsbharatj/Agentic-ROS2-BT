"""A tiny kinematic world and scripted VLM answers. No physics, no ROS, no real VLM."""
import json
import math

from agentic_policy.geometry import BOX_WALL_H, CUBE, square_corners
from agentic_policy.synthetic import default_camera, render

TREE = '''<root BTCPP_format="4" main_tree_to_execute="M"><BehaviorTree ID="M"><Sequence>
<LocateObjects box_pose="{b}"/><Fallback><ReplaySegment recording="drop"/><PlaceAt target="{b}" record_as="drop"/></Fallback>
</Sequence></BehaviorTree></root>'''


class FakeIO:
    """Implements the RosIO surface the policies use, plus reset/truth (the Referee surface)."""

    def __init__(self, scene, rec_dir=None, miss=()):
        self.rec_dir, self.miss, self.handler, self.log = rec_dir, set(miss), None, []
        self.reset(scene)

    def reset(self, scene):
        self.scene = json.loads(json.dumps(scene))
        self.held, self.width, self.tip = None, 0.09, (0.2, 0.0, 0.3, 0.0)

    def truth(self):
        b = self.scene['box']
        return dict(cubes={}, box=b, in_box=[n for n, c in self.scene['cubes'].items()
                                             if max(abs(c[0] - b[0]), abs(c[1] - b[1])) < 0.09])

    def sleep_sim(self, s): pass
    def create_subscription(self, *a): self.sub = a; return a
    def destroy_subscription(self, s): self.sub = None
    def status(self, t): self.log.append(t)
    def camera(self): return default_camera()
    def image(self): return render(self.scene)
    def tip_pose(self): return self.tip
    def gripper_width(self): return self.width
    def describe(self): return json.dumps(dict(nodes=[], example_tree='<BehaviorTree ID="SECRET"/>'))
    def validate(self, xml): return True, []
    def serve_locate(self, h): self.handler = h

    def skill(self, name, x=0, y=0, z=0, yaw=0, value=0):
        if name == 'home':
            self.held, self.width, self.tip = None, 0.09, (0.2, 0.0, 0.3, 0.0)
        elif name == 'move_to':
            self.tip = (x, y, z, yaw)
            if self.held:
                self.scene['cubes'][self.held][:2] = [x, y]
        elif name == 'set_gripper':
            self.width, self.held = value, None
            if value < CUBE and self.tip[2] < 0.03:
                for n, c in self.scene['cubes'].items():
                    if math.dist(c[:2], self.tip[:2]) < 0.015 and n not in self.miss:
                        self.held, self.width = n, CUBE
        return dict(skill=name, success=True, failure_code='', message='', sim_duration=1.0, plan_wall_s=0.1, gripper_width=self.width)

    def execute(self, xml, max_looks, timeout_s):
        ev = []

        def leaf(node, ok=True, code='', dur=1.0, plan=0.2, **kw):
            ev.append(dict(node=node, name=node, to='SUCCESS' if ok else 'FAILURE', failure_code=code, sim_duration=dur,
                           plan_wall_s=plan, **{'from': 'RUNNING'}, **kw))
        for _ in range(max_looks):
            ok, o = self.handler()
            if not ok:
                return dict(success=False, failure_code='locate_failed', events=ev)
            if not o['cubes']:
                return dict(success=True, failure_code='', events=ev)
            for c in o['cubes']:
                leaf('Approach'), leaf('Grasp'), leaf('Carry')
                f = self.rec_dir / 'drop.json'
                if f.exists():
                    leaf('ReplaySegment', plan=0.0)
                    x, y = json.loads(f.read_text())['xy']
                else:
                    leaf('ReplaySegment', False, 'no_recording', 0.0, 0.0)
                    leaf('PlaceAt', plan=0.5)
                    x, y = o['box']['x'], o['box']['y']
                    f.write_text(json.dumps(dict(name='drop', times=[0, 1.0], xy=[x, y])))
                if c['name'] not in self.miss:
                    self.scene['cubes'][c['name']][:2] = [x, y]
        return dict(success=False, failure_code='max_looks', events=ev)


def seen(scene, jitter=0.0):
    """What a perfect VLM would answer for this scene."""
    cam, b = default_camera(), scene['box']

    def px(pts, z): return [[v + jitter for v in cam.to_pixel(*p, z)] for p in pts]
    cubes = []
    for n, (x, y, yaw) in scene['cubes'].items():
        inside = max(abs(x - b[0]), abs(y - b[1])) < 0.09
        cubes.append(dict(color=n[5:], where='in_box' if inside else 'table', center=px([(x, y)], CUBE)[0],
                          corners=px(square_corners(x, y, yaw, 0.02), CUBE)))
    return dict(cubes=cubes, unexpected_objects=[],
                box=dict(center=px([b[:2]], BOX_WALL_H)[0], corners=px(square_corners(*b, 0.09), BOX_WALL_H)))


def plan(tree=TREE):
    return dict(tree_xml=tree, segments=[dict(name='approach', kind='variable', reason='cube moves', recording=None),
                                         dict(name='drop', kind='fixed', reason='same poses', recording='drop')])


def perfect_vlm(io, trees=None):
    """Responder for FakeVLM that reads the fake world and plays vlm_only one action at a time."""
    todo = []

    def act(action, **kw):
        return dict(dict(action=action, target_pixel=None, pixel_plane='cube_top', height_m=None, edge_pixels=None, opening_m=None), **kw)

    def answer(purpose, prompt, png):
        if purpose == 'locate':
            return seen(io.scene)
        if purpose == 'plan':
            return plan(trees.pop(0) if trees else TREE)
        if not todo:
            s = seen(io.scene)
            left = [c for c in s['cubes'] if c['where'] == 'table']
            if left:
                c = left[0]
                todo.extend([act('move_to', target_pixel=c['center'], edge_pixels=c['corners'][:2], height_m=0.12),
                             act('move_to', height_m=0.02), act('set_gripper', opening_m=0.0), act('move_to', height_m=0.2),
                             act('move_to', target_pixel=s['box']['center'], pixel_plane='box_rim', height_m=0.2),
                             act('move_to', height_m=0.12), act('set_gripper', opening_m=0.09), act('move_to', height_m=0.2)])
            else:
                todo.append(act('done'))
        return dict(observation='o', notes='n', actions=[todo.pop(0)])
    return answer
