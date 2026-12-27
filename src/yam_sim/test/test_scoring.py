import importlib.util
import math
import pathlib

import pytest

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


def test_stress_world_is_complete():
    import importlib.util
    import xml.etree.ElementTree as ET
    pytest.importorskip('launch_ros')
    here = pathlib.Path(__file__).parents[1]
    spec = importlib.util.spec_from_file_location('sim_launch', here / 'launch' / 'sim.launch.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    base = (here / 'worlds' / 'yam_cell.sdf').read_text()
    old, new = (ET.fromstring(t).find('world').findall('model') for t in (base, m.stress_world(base)))
    names = [x.get('name') for x in new]
    assert len(names) == len(set(names)) == len(old) + 5
    assert set(names) - {x.get('name') for x in old} == {'box_right', *m.MORE_CUBES}
    right = next(x for x in new if x.get('name') == 'box_right')
    assert right.find('pose').text == '0.28 -0.27 0 0 0 0' and len(right.findall('.//collision')) == 7
