import importlib.util
import math
import pathlib

spec = importlib.util.spec_from_file_location('scene_manager', pathlib.Path(__file__).parents[1] / 'scripts' / 'scene_manager.py')
sm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sm)
BOX = (0.30, 0.27, 0.0)


def test_cubes_in_the_box_count():
    assert sm.inside((0.30, 0.27, 0.022), BOX)
    assert sm.inside((0.31, 0.20, 0.042), BOX)       # on top of another cube


def test_fallen_through_does_not_count():
    assert not sm.inside((0.30, 0.27, 0.010), BOX)
    assert not sm.inside((0.30, 0.27, -0.5), BOX)


def test_outside_or_on_the_rim_does_not_count():
    assert not sm.inside((0.30, 0.10, 0.02), BOX)
    assert not sm.inside((0.30, 0.27, 0.10), BOX)


def test_box_yaw_is_used():
    corner = (0.30 + 0.115, 0.27, 0.022)
    assert not sm.inside(corner, BOX)
    assert sm.inside(corner, (0.30, 0.27, math.pi / 4))
