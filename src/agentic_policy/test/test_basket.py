"""Basket task: geometry of the two views, grasp rule, and both policies' hooks. No simulator, no VLM."""
import math

import numpy as np
import pytest
from agentic_policy import basket as B
from agentic_policy import planner
from agentic_policy.geometry import Camera
from agentic_policy.vlm import inline_schema

INSTRUCTION = 'pick up the tomato sauce and place it in the basket'


def views():
    """Roughly LIBERO's hand camera at the look pose and its front camera."""
    left = Camera(469, 469, 360, 360, 720, 720, (-0.05, 0.0, 0.68), np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]]))
    right = Camera(869, 869, 360, 360, 720, 720, (0.8966, 0.0, 0.65),
                   np.array([[0, 0.52877, -0.84877], [1, 0, 0], [0, -0.84877, -0.52877]]))
    return B.TwoViews(left, right)


def seen(name, x, y, top, size, target=False, where='floor', dx=0.0):
    v = views()
    left, right = v.to_pixels(x, y, top)
    a, b = size[0] / 2, size[1] / 2
    return dict(name=name, is_target=target, where=where, top_left_view=[left[0] + dx, left[1]], top_right_view=right,
                corners_left_view=[v.to_pixels(x + i * a, y + j * b, top)[0] for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def scene(*objects, basket=(0.0, 0.26)):
    v, (x, y) = views(), basket
    rim = [v.to_pixels(x + i * B.BASKET[0] / 2, y + j * B.BASKET[1] / 2, B.RIM)[0] for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return B.FloorSeen(objects=list(objects), basket=dict(corners_left_view=rim))


def test_height_is_measured_from_two_views():
    out = B.measure(scene(seen('can', 0.05, -0.1, 0.076, (.063, .063), True), seen('box', -0.15, 0.06, 0.018, (.08, .043))), views(), 'tomato_sauce')
    c, o = out['cubes'][0], out['others'][0]
    assert (c['name'], c['x'], c['y'], c['top']) == ('tomato_sauce', *(pytest.approx(v, abs=1e-4) for v in (0.05, -0.1, 0.076)))
    assert c['z'] == pytest.approx(0.046, abs=1e-4) and o['z'] == B.Z_LOW  # one rule for tall and flat items
    assert out['box']['y'] == pytest.approx(0.26, abs=1e-4) and out['box']['yaw'] == pytest.approx(0, abs=1e-6) and not out['error']
    assert o['size'] == [pytest.approx(.08, abs=1e-4), pytest.approx(.043, abs=1e-4)]


def test_bad_marks_and_missing_target_are_errors_not_success():
    v = views()
    out = B.measure(scene(seen('can', 0.05, -0.1, 0.076, (.063, .063), True, dx=60)), v, 't')
    assert not out['cubes'] and 'not the same spot' in out['error']
    assert B.measure(scene(seen('can', 0.05, -0.1, 0.076, (.063, .063))), v, 't')['error'] == 'target not seen'
    done = B.measure(scene(seen('can', 0.0, 0.26, 0.09, (.063, .063), True, 'in_basket')), v, 't')
    assert done['in_box'] == ['t'] and not done['cubes'] and not done['error']


def test_rectangle_turned():
    v = views()
    for deg in (-40, -10, 0, 25, 44):
        a = math.radians(deg)
        c, s = math.cos(a), math.sin(a)
        px = [v.left.to_pixel(0.05 + c * i - s * j, -0.1 + s * i + c * j, 0.02) for i, j in ((-.04, -.02), (.04, -.02), (.04, .02), (-.04, .02))]
        for order in (px, px[1:] + px[:1], px[::-1]):
            x, y, yaw, along, across = B.rectangle(order, v, 0.02)
            assert (x, y, along, across) == tuple(map(pytest.approx, (0.05, -0.1, .08, .04)))
            assert yaw == pytest.approx(a)


def obj(x, y, size, top, yaw=0.0):
    return dict(name='o', x=x, y=y, z=B.grasp_height(top), yaw=yaw, top=top, size=list(size))


def test_grasp_rule():
    flat = obj(0.05, -0.1, (.08, .043), 0.018)
    assert B.choose_grasp(flat, [])['yaw'] == 0.0  # closes along y, across the narrow side
    can = obj(0.1, -0.2, (.063, .063), 0.076)      # beside the hand: too long to turn, so move along the item, away from the can
    g = B.choose_grasp(flat, [can])
    assert g['yaw'] == 0.0 and g['x'] < 0.04 and g['grasp']['gap'] > 0 > B._gap(0.05, -0.1, math.pi / 2, B.HAND, can)
    juice = obj(0.05, -0.1, (.053, .053), 0.131)
    near = obj(0.05, -0.17, (.05, .05), 0.131)
    assert abs(B.choose_grasp(juice, [near])['yaw']) == pytest.approx(math.pi / 2)  # turns away from the neighbour
    assert B.choose_grasp(juice, [], other_axis=True)['yaw'] in (0.0, pytest.approx(-math.pi / 2))


def test_prompts_and_schemas():
    t, v = B.BasketTask(INSTRUCTION), views()
    assert t.target == 'tomato_sauce'
    text = t.plan_prompt(v, planner.PLAN_PROMPT).format(nodes='{}', max_looks=6)
    assert INSTRUCTION in text and '{gauge}' in text and '{{' not in text and str(B.RELEASE) in text
    system = t.system(v, 'ONE action', 60)
    assert INSTRUCTION in system and '{' not in system
    for m in (B.FloorSeen, t.step_schema(1)):
        assert '$ref' not in str(inline_schema(m))
    with pytest.raises(ValueError):
        B.BasketTask('open the drawer')


def test_vlm_only_marks():
    v, tip = views(), (0.0, 0.0, 0.3, 0.2)
    left, right = v.to_pixels(0.05, -0.1, 0.076)
    base = dict(action='move_to', mark_left_view=None, mark_right_view=None, mark_height_m=None, height_m=0.25, edge_pixels=None, opening_m=None)

    def go(**kw):
        return B.BasketTask.resolve(B.Action(**dict(base, **kw)), tip, v)
    x, y, z, yaw, note = go(mark_left_view=left, mark_right_view=right)
    assert (x, y, z, yaw) == (pytest.approx(0.05, abs=1e-4), pytest.approx(-0.1, abs=1e-4), 0.25, 0.2) and 'height=0.076' in note
    assert go()[:2] == (0.0, 0.0)
    assert go(mark_right_view=right, mark_height_m=0.076)[:2] == (pytest.approx(0.05, abs=1e-4), pytest.approx(-0.1, abs=1e-4))
    with pytest.raises(ValueError, match='both views'):
        go(mark_left_view=left)
    with pytest.raises(ValueError, match='height_m'):
        go(height_m=2.0)


def test_later_looks_remember_the_target(tmp_path):
    from agentic_policy.vlm import FakeVLM
    looks = [scene(seen('blue can', 0.05, -0.1, 0.076, (.063, .063), True), seen('red can', -0.15, 0.06, 0.076, (.063, .063))).model_dump(),
             scene(seen('blue can', 0.0, 0.26, 0.09, (.063, .063), True, 'in_basket')).model_dump()]
    vlm, task = FakeVLM(tmp_path, lambda *_: looks.pop(0)), B.BasketTask(INSTRUCTION)
    image = np.zeros((720, 1440, 3), np.uint8)
    first, second = task.locate(vlm, image, views())[0], task.locate(vlm, image, views())[0]
    assert first['cubes'] and second['in_box'] == ['tomato_sauce'] and not second['cubes']
    prompts = [c['prompt'] for c in vlm.calls]
    assert 'EARLIER' not in prompts[0] and 'identified as "blue can"' in prompts[1] and 'red can [' in prompts[1]
    assert B.BasketTask(INSTRUCTION).memory == ''


class HandIO:
    """An item clings to the open gripper until it has been dropped `sticky` times."""

    def __init__(self, sticky):
        self.sticky, self.log, self.width = sticky, [], 0.08

    def skill(self, name, value=0.0, **kw):
        self.log.append((name, value, kw))
        if name == 'set_gripper':
            if value == 0:
                self.width = 0.053 if self.sticky else 0.001
            else:
                self.width, self.sticky = 0.08, max(0, self.sticky - 1)
        return dict(success=True, failure_code='', message='', gripper_width=self.width, sim_duration=1.0, plan_wall_s=0.0)

    def image(self): return np.zeros((720, 1440, 3), np.uint8)
    def camera(self): return views()
    def status(self, _): pass


def service(tmp_path, io, looks, max_looks=6):
    from agentic_policy.library import Library
    from agentic_policy.policy_vlm_bt import LocateService
    from agentic_policy.vlm import FakeVLM
    lib = Library(tmp_path / 'lib', tmp_path / 'rec')
    lib.activate(lib.add(dict(box=[0.0, 0.26, 0.0], unexpected=0), '', dict(segments=[])))
    return LocateService(io, FakeVLM(tmp_path / 'log', lambda *_: looks.pop(0)), lib, max_looks, B.BasketTask(INSTRUCTION))


def held_and_in():
    return (scene(seen('can', -0.05, 0.05, 0.25, (.063, .063), True, 'held')).model_dump(),
            scene(seen('can', 0.0, 0.26, 0.09, (.063, .063), True, 'in_basket')).model_dump())


def test_held_at_home_is_dropped_again(tmp_path):
    held, inside = held_and_in()
    assert B.measure(B.FloorSeen.model_validate(held), views(), 't')['held']
    io = HandIO(sticky=1)
    svc = service(tmp_path, io, [held, inside])
    ok, found = svc.handle()
    assert ok and found['in_box'] == ['tomato_sauce'] and svc.looks == 2
    assert [c[0] for c in io.log] == ['set_gripper', 'move_to', 'move_to', 'set_gripper', 'move_to', 'home']
    assert io.log[2][2]['z'] == B.RELEASE and len(svc.skills) == 6 and all(s['auto'] for s in svc.skills)


def test_held_but_nothing_there_does_not_wave_the_arm_about(tmp_path):
    held, inside = held_and_in()
    io = HandIO(sticky=0)  # the VLM was wrong: the fingers meet nothing
    svc = service(tmp_path, io, [held, held, inside])
    ok, found = svc.handle()
    assert not ok and 'clings' in found['error'] and [c[0] for c in io.log] == ['set_gripper', 'home']
    assert svc.handle()[0]  # the tree may look again


def test_all_policies_are_told_the_same():
    from agentic_policy import policy_vlm_skills as S
    t, v = B.BasketTask(INSTRUCTION), views()
    facts = t.facts(6)
    tree = t.plan_prompt(v, planner.PLAN_PROMPT).format(nodes='{}', max_looks=6)
    skills = S.SYSTEM.format(instruction=INSTRUCTION, views=t.views(v), facts=facts, steps=40)
    assert facts in tree and facts in skills and 'cling' in t.system(v, 'ONE action', 60)
    v.instruction = 'please go on: ' + INSTRUCTION
    assert 'please go on' in t.system(v, 'ONE action', 60) and t.target == 'tomato_sauce'


class SkillIO(HandIO):
    def __init__(self):
        super().__init__(0)
        self.where, self.miss = 'floor', 1

    def gripper_width(self): return self.width

    def skill(self, name, **kw):
        self.log.append((name, 0, kw))
        ok = True
        if name == 'grasp':
            ok, self.miss = not self.miss, 0
            self.width = 0.05 if ok else 0.08
        elif name in ('place_at', 'home', 'approach'):
            if name == 'place_at' and self.width == 0.05:
                self.where = 'in_basket'
            self.width = 0.08
        return dict(skill=name, success=ok, failure_code='' if ok else 'missed_grasp', message='ok', sim_duration=1.0, plan_wall_s=0.0,
                    gripper_width=self.width)


def test_vlm_skills_picks_after_a_miss(tmp_path):
    from agentic_policy import policy_vlm_skills as S
    from agentic_policy.library import Library
    from agentic_policy.vlm import FakeVLM, inline_schema
    assert '$ref' not in str(inline_schema(S.Step))
    io = SkillIO()
    plan = ['approach', 'grasp', 'carry', 'approach', 'grasp', 'carry', 'place', 'look', 'done']

    def answer(purpose, prompt, _):
        if purpose == 'locate':
            return scene(seen('can', 0.0, 0.26, 0.09, (.063, .063), True, 'in_basket') if io.where == 'in_basket' else
                         seen('can', 0.05, -0.1, 0.076, (.063, .063), True)).model_dump()
        return dict(observation='', notes='', actions=[dict(action=plan.pop(0), recording='drop' if len(plan) == 2 else None)])
    vlm = FakeVLM(tmp_path / 'log', answer)
    out = S.run(io, vlm, Library(tmp_path / 'lib', tmp_path / 'rec'), B.BasketTask(INSTRUCTION))
    assert out['claimed_success'] and io.where == 'in_basket' and len(vlm.calls) == 11
    codes = [s['failure_code'] for s in out['skills']]
    assert codes[1:3] == ['missed_grasp', 'not_holding'] and out['skills'][-1]['message'].endswith('the item is in the basket')
    place = next(k for n, _, k in io.log if n == 'place_at')
    assert place['z'] == B.RELEASE and place['record_as'] == 'drop'
    assert 'missed_grasp' in vlm.calls[3]['prompt']
