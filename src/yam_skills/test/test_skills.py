import json
import math
import os
import pathlib
import re
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from yam_skills import recording
from yam_skills.kinematics import LIMITS, fk_down, ik_down

URDF = pathlib.Path(__file__).parents[2] / 'yam_description' / 'urdf' / 'yam.urdf.xacro'
SPEED = [2.0] * 3 + [3.0] * 3


def rot(axis, t):
    a = np.array(axis, float)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * k + (1 - math.cos(t)) * k @ k


def urdf_fk(q):
    """Fingertip pose from the URDF itself, to check the closed-form numbers against."""
    m, link, joints = np.eye(4), 'base', {j.find('child').get('link'): j for j in ET.parse(URDF).getroot().findall('joint') if j.find('child') is not None}
    chain, link = [], 'tcp'
    while link != 'base':
        chain.append(joints[link])
        link = joints[link].find('parent').get('link')
    for j in reversed(chain):
        o = j.find('origin')
        r, p, y = map(float, o.get('rpy', '0 0 0').split())
        t = np.eye(4)
        t[:3, :3] = rot((0, 0, 1), y) @ rot((0, 1, 0), p) @ rot((1, 0, 0), r)
        t[:3, 3] = list(map(float, o.get('xyz').split()))
        m = m @ t
        if j.get('type') == 'revolute':
            t = np.eye(4)
            t[:3, :3] = rot(list(map(float, j.find('axis').get('xyz').split())), q[int(re.sub(r'\D', '', j.get('name'))) - 1])
            m = m @ t
    return m


def test_cube_region_is_reachable_with_any_yaw():
    for x in np.linspace(0.24, 0.39, 6):
        for y in np.linspace(-0.24, 0.08, 7):
            for z in (0.02, 0.12):
                for yaw in np.linspace(-math.pi, math.pi, 9):
                    q = ik_down(x, y, z, yaw)
                    assert q and all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS))
                    m = urdf_fk(q)
                    assert np.allclose(m[:3, 3], (x, y, z), atol=1e-4)
                    assert np.allclose(m[:3, 2], (0, 0, -1), atol=1e-4)
                    # fingers (tool x) open along world y at yaw 0, counter-clockwise positive, modulo 180 degrees
                    assert abs(m[:3, 0] @ (-math.sin(yaw), math.cos(yaw), 0)) == pytest.approx(1, abs=1e-6)
                    assert fk_down(q)[:3] == pytest.approx((x, y, z), abs=1e-6)


@pytest.mark.parametrize('box', [(0.30, 0.27), (0.38, 0.24), (0.36, 0.23), (0.20, 0.32)])
def test_box_positions(box):
    assert ik_down(*box, 0.12, 0.0)


def test_recording_round_trip_and_checks(tmp_path):
    d = str(tmp_path / 'new')
    q = [[0, 1, 1, 0, 0, 0], [0.01, 1, 1, 0, 0, 0]]
    recording.save(d, 'drop', q, [0.038, 0.075], [0.0, 0.02], {'box': [0.3, 0.27, 0.0]})
    got = recording.load(d, 'drop', LIMITS, SPEED)
    assert set(got) == {'name', 'joints', 'gripper', 'times', 'created', 'env_signature'}
    assert os.listdir(d) == ['drop.json']
    for bad in ('../x', '', 'a/b'):
        with pytest.raises(ValueError):
            recording.load(d, bad, LIMITS, SPEED)
    with pytest.raises(FileNotFoundError):
        recording.load(d, 'other', LIMITS, SPEED)
    for change in ({'times': [0.0, 0.0]}, {'times': [0.0, 0.001]}, {'joints': [q[0], [9, 1, 1, 0, 0, 0]]}, {'gripper': [0.0]}, {'times': [0.0, None]}):
        (tmp_path / 'new' / 'bad.json').write_text(json.dumps({**got, **change}))
        with pytest.raises(ValueError):
            recording.load(d, 'bad', LIMITS, SPEED)
