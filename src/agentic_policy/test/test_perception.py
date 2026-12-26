import math
import random

import pytest
from agentic_policy import perception as P
from agentic_policy.geometry import CUBE, Camera, down_rotation, wrap90, wrap180
from agentic_policy.policy_vlm_bt import choose_yaw
from agentic_policy.scenes import build_scenes
from agentic_policy.synthetic import default_camera
from fakes import seen


@pytest.mark.parametrize('up', ['+x', '-x', '+y', '-y'])
def test_projection_round_trip(up):
    cam = Camera(1066, 1066, 480, 360, rotation=down_rotation(up))
    for z in (0, CUBE, 0.08):
        assert cam.to_world(*cam.to_pixel(0.41, -0.2, z), z) == pytest.approx((0.41, -0.2))


def test_image_axes_match_contract():
    cam = default_camera()
    u0, v0 = cam.to_pixel(0.32, 0.03, 0)
    assert (u0, v0) == pytest.approx((480, 360))
    assert cam.to_pixel(0.42, 0.03, 0)[1] < v0  # up is +x
    assert cam.to_pixel(0.32, -0.07, 0)[0] > u0  # right is -y


def test_cube_top_plane_matters():
    cam = default_camera()
    px = cam.to_pixel(0.39, -0.24, CUBE)
    assert math.dist(cam.to_world(*px, CUBE), (0.39, -0.24)) < 1e-9
    assert 0.01 < math.dist(cam.to_world(*px, 0), (0.39, -0.24)) < 0.015


def test_perfect_pixels_give_truth():
    sc = build_scenes(5)[0]
    out = P.to_world(P.SceneSeen(**seen(sc)), default_camera())
    assert len(out['cubes']) == 4 and not out['problems']
    for c in out['cubes']:
        x, y, yaw = sc['cubes'][c['name']]
        assert (c['x'], c['y']) == pytest.approx((x, y)) and abs(wrap90(c['yaw'] - yaw)) < 1e-6
    assert (out['box']['x'], out['box']['y']) == pytest.approx(sc['box'][:2])


def test_bad_corners_are_reported_not_used():
    sc = build_scenes(5)[0]
    s = seen(sc)
    s['cubes'][0]['corners'][2] = [0, 0]
    out = P.to_world(P.SceneSeen(**s), default_camera())
    assert len(out['cubes']) == 3 and 'square' in out['problems'][0]


def test_cube_in_box_is_not_on_table():
    sc = build_scenes(5)[0]
    sc['cubes']['cube_red'][:2] = [0.31, 0.26]
    s = seen(sc)
    s['cubes'][0]['where'] = 'table'  # the VLM got it wrong
    out = P.to_world(P.SceneSeen(**s), default_camera())
    assert out['in_box'] == ['cube_red'] and len(out['cubes']) == 3


def test_grasp_yaw_avoids_neighbour():
    c = dict(x=0.3, y=0.0, yaw=0.0)  # fingers along y
    assert choose_yaw(c, []) == 0
    assert abs(choose_yaw(c, [dict(x=0.3, y=0.09)])) == pytest.approx(math.pi / 2)
    assert choose_yaw(c, [dict(x=0.39, y=0.0)]) == 0


def test_wraps():
    r = random.Random(0)
    for _ in range(100):
        a = r.uniform(-9, 9)
        assert -math.pi / 4 <= wrap90(a) < math.pi / 4 and math.isclose(math.cos(4 * wrap90(a)), math.cos(4 * a), abs_tol=1e-9)
        assert -math.pi / 2 <= wrap180(a) < math.pi / 2


def test_grip_keeps_fingers_off_the_box():
    """Seed 1, scene 4 of the first comparison: the grip put a finger against the box and all tries failed."""
    cube, box = dict(x=0.315, y=0.074, yaw=-0.497), dict(x=0.36, y=0.23, yaw=0.0)
    assert choose_yaw(cube, []) == cube['yaw']
    turned = choose_yaw(cube, [], box)
    assert abs(turned - cube['yaw']) == pytest.approx(math.pi / 2)
    assert choose_yaw(cube, [], dict(x=0.30, y=0.40, yaw=0.0)) == cube['yaw']


def test_second_try_uses_the_other_grip():
    cube = dict(x=0.3, y=0.0, yaw=0.2)
    assert abs(choose_yaw(cube, [], other_axis=True) - choose_yaw(cube, [])) == pytest.approx(math.pi / 2)
