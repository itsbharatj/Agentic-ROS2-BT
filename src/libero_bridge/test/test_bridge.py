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
        self.w = float(np.clip(self.w - 0.02 * np.sign(a[6]), self.object if a[6] > 0 else 0, 0.08))
        return self.state()


def arm(tmp_path, **kw):
    sim = FakeArm(**kw)
    a = K.Arm(sim.step, tmp_path)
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
