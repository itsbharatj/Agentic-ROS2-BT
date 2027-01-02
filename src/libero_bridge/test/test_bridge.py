"""Skills on a kinematic stand-in arm, and scene bookkeeping. No simulator, no ROS."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT.parent / 'agentic_policy')]
from libero_bridge import skills as K  # noqa: E402
from libero_bridge.experiment import build_scenes, expected_reuse  # noqa: E402


class FakeArm:
    """Moves 40% of each requested step. An object of the given width sits between the fingers below z_top."""

    def __init__(self, width=0.05, floor=0.0):
        self.tip, self.rot, self.w, self.n = np.array([-0.2, 0, 0.3]), K.rotation(0.3), 0.04, 0
        self.object, self.floor = width, floor
        self.sticky = True  # as long as this is set, the item clings to the open gripper

    def state(self):
        return dict(tip=self.tip.tolist(), rot=self.rot.tolist(), joints=[*self.tip.tolist(), 0, 0, 0, 0], fingers=[self.w / 2, -self.w / 2],
                    width=self.w, t=0.05 * self.n, steps=self.n)

    def step(self, a):
        assert len(a) == 7 and max(map(abs, a)) <= 1 + 1e-9  # LIBERO's action range
        self.n += 1
        self.tip = self.tip + 0.4 * 0.05 * np.array(a[:3])
        self.tip[2] = max(self.tip[2], self.floor)
        v = 0.4 * 0.5 * np.array(a[3:6])
        if np.linalg.norm(v) > 1e-9:
            self.rot = K._axis_rot(v / np.linalg.norm(v), np.linalg.norm(v)) @ self.rot
        if a[6] < 0 and not self.sticky and self.tip[1] > 0.2 and self.w > 0.07:
            self.object = 0.0  # gone into the basket
        self.w = float(np.clip(self.w - 0.02 * np.sign(a[6]), self.object if a[6] > 0 else 0, 0.08))
        return self.state()


def arm(tmp_path, sticky=False, **kw):
    sim = FakeArm(**kw)
    sim.sticky = sticky
    a = K.Arm(sim.step, tmp_path)
    a.sim = sim
    a.reset(sim.state())
    return a


def test_pick_record_and_replay(tmp_path):
    a, t = arm(tmp_path), (0.05, -0.1, 0.05, 0.4)
    assert a.run('home')['success'] and a.tip()[:3] == pytest.approx(K.LOOK_POSE[:3], abs=0.004)
    assert a.run('approach', t)['success'] and a.tip() == pytest.approx((0.05, -0.1, 0.15, 0.4), abs=0.06)
    for name in ('grasp', 'carry'):
        assert a.run(name, t)['success']
    assert a.run('replay', recording='drop')['failure_code'] == 'no_recording'
    r = a.run('place_at', (0.0, 0.26, 0.18, 0.0), record_as='drop')
    assert r['success'] and not a.held() and a.at_carry()
    d = json.loads((tmp_path / 'drop.json').read_text())
    assert {'name', 'joints', 'gripper', 'times', 'created', 'env_signature'} <= set(d)
    assert min(p[2] for p in d['tips']) == pytest.approx(0.18, abs=0.005)
    a.sim.object = 0.05
    for name in ('approach', 'grasp', 'carry'):
        a.run(name, t)
    again = a.run('replay', recording='drop')
    assert again['success'] and again['sim_duration'] == pytest.approx(r['sim_duration'], abs=0.051) and not a.held()
    a.run('home')
    assert a.run('replay', recording='drop')['failure_code'] == 'bad_start'


def test_failures_are_reported(tmp_path):
    a, t = arm(tmp_path, width=0.0), (0.05, -0.1, 0.05, 0.0)
    assert a.run('grasp', t)['failure_code'] == 'bad_start'
    a.run('approach', t)
    r = a.run('grasp', t)
    assert r['failure_code'] == 'missed_grasp' and a.tip()[2] > 0.13
    assert a.run('carry')['failure_code'] == 'dropped'
    assert a.run('move_to', (2.0, 0, 0.3, 0))['failure_code'] == 'no_plan'
    assert a.run('set_gripper', value=0.2)['failure_code'] == 'aborted'


def test_contact_on_the_way_down_closes_there(tmp_path):
    a, t = arm(tmp_path, floor=0.045), (0.05, -0.1, 0.037, 0.0)
    a.run('approach', t)
    r = a.run('grasp', t)
    assert r['success'] and 'touched something' in r['message']
    a, t = arm(tmp_path, floor=0.055), (0.05, -0.1, 0.037, 0.0)
    a.run('approach', t)
    r = a.run('grasp', t)
    assert r['failure_code'] == 'missed_grasp' and 'stands on' in r['message'] and not a.held()


def test_cancel(tmp_path):
    a = arm(tmp_path)
    a.cancelled = lambda: a.s['steps'] > 5
    assert a.run('home')['failure_code'] == 'aborted' and a.s['steps'] == 6


def test_heights_fit_together():
    from agentic_policy import basket as B
    assert (B.RIM, B.SAFE_EMPTY, B.SAFE_HELD) == (K.RIM, K.SAFE_Z, K.CARRY_POSE[2])
    assert K.CARRY_POSE[2] - K.MAX_HANG > K.RIM and B.RELEASE - K.MAX_HANG > 0.01 and B.RELEASE > K.RIM


def test_scenes():
    f = ROOT / 'init_positions.json'
    s = build_scenes(f, range(10), [0, 1])
    assert len(s) == 20 and [x['phase'] for x in s] == ['A'] + ['B'] * 19
    assert s[0]['cubes'].keys() == {'alphabet_soup'} and s[12]['task'] == 2 and s[12]['init'] == 1
    assert expected_reuse(s[:10]) == 6
    assert all(math.dist(x['box'][:2], (0, 0.26)) < 0.03 for x in s)


def test_wrong_item_in_basket_is_counted():
    from libero_bridge.summary import wrong_in_basket
    assert wrong_in_basket(dict(box=[0, 0.26, 0], others=dict(can=[0.02, 0.24, 0.1], milk=[0.1, -0.2, 0.07]))) == ['can']


def test_item_that_clings_to_the_gripper_is_a_failed_drop(tmp_path):
    a, t, box = arm(tmp_path, sticky=True), (0.05, -0.1, 0.05, 0.4), (0.0, 0.26, 0.18, 0.0)
    for name in ('approach', 'grasp', 'carry'):
        assert a.run(name, t)['success']
    r = a.run('place_at', box, record_as='drop')
    assert r['failure_code'] == 'place_failed' and 'did not leave' in r['message']
    assert a.held() and a.at_carry() and r['gripper_width'] < 0.06  # below the executor's 0.065, so it knows the item is still held
    assert not (tmp_path / 'drop.json').exists()  # a failed drop is not worth recording
    a.sim.sticky = False
    assert a.run('place_at', box, record_as='drop')['success'] and not a.held()
    a.sim.object, a.sim.sticky = 0.05, True
    for name in ('approach', 'grasp', 'carry'):
        assert a.run(name, t)['success']
    r = a.run('replay', recording='drop')
    assert r['failure_code'] == 'place_failed' and a.held() and a.at_carry()
    a.sim.sticky = False
    assert a.run('replay', recording='drop')['success'] and not a.held() and a.s['width'] > 0.07


def test_gripper_that_does_not_close_is_no_grasp(tmp_path):
    a, t = arm(tmp_path, width=0.08), (0.05, -0.1, 0.05, 0.0)
    a.run('approach', t)
    r = a.run('grasp', t)
    assert r['failure_code'] == 'missed_grasp' and 'did not close' in r['message'] and not a.held()


def test_added_items_are_not_wrong_items():
    from libero_bridge.summary import wrong_in_basket
    assert wrong_in_basket(dict(box=[0, 0.26, 0], others=dict(perturbation_d03_0=[0, 0.26, 0.1]))) == []


def test_pro_scenes(tmp_path):
    from libero_bridge.experiment import pro_scenes
    names = {t: d['instruction'].replace(' ', '_') for t, d in enumerate(json.loads((ROOT / 'init_positions.json').read_text())['tasks'])}
    for folder, case in (('00_base', 'BASE'), ('02_dynamic', 'D01')):
        (tmp_path / folder).mkdir()
        for t in (1, 8):
            (tmp_path / folder / f'{case}__{names[t]}.bddl').write_text('')
    s = pro_scenes(ROOT / 'init_positions.json', [1, 8], [20], ['BASE', 'D01'], names, tmp_path)
    assert [(x['index'], x['phase'], x['task'], x['init']) for x in s] == [(0, 'BASE', 1, 20), (1, 'D01', 1, 20), (2, 'BASE', 8, 20), (3, 'D01', 8, 20)]
    assert all(Path(x['bddl']).exists() for x in s)
    with pytest.raises(FileNotFoundError):
        pro_scenes(ROOT / 'init_positions.json', [1], [20], ['D02'], names, tmp_path)


def test_oracle_picks_sensible_skills():
    from libero_bridge.oracle import next_skill

    def p(state, look, last):
        return f'STATE: {state}; last call: {last}\nRECORDINGS: none\nLAST LOOK (x): {look}\nYOUR NOTES'
    floor = 'the item on the floor at x=0'
    assert next_skill(p('holding nothing', floor, 'nothing done yet')) == 'approach'
    assert next_skill(p('holding nothing', floor, 'approach -> ok')) == 'grasp'
    assert next_skill(p('holding nothing', floor, 'grasp -> FAILED missed_grasp')) == 'look'
    assert next_skill(p('holding milk', floor + ' (picked up since)', 'grasp -> ok')) == 'carry'
    assert next_skill(p('holding milk', floor + ' (picked up since)', 'carry -> ok')) == 'place'
    assert next_skill(p('holding milk', floor, 'place -> FAILED place_failed')) == 'place'
    assert next_skill(p('holding nothing', floor + ' (released over basket since)', 'place -> ok')) == 'look'
    assert next_skill(p('holding nothing', 'the item is in the basket', 'look -> ok')) == 'done'
