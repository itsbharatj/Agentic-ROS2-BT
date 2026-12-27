"""The opt-in nodes: several boxes, cube filters, waypoints and the safety pause."""
import json
import threading
import time

import pytest
import rclpy
from std_msgs.msg import Bool

from agentic_bt_interfaces.srv import DescribeNodes
from test_bt_executor import CLEAR, CUBES, SIM_DURATION, Harness, body, wait

L = '<Home/><LocateObjects box_pose="{b}"/>'
PICK = '<Approach target="{p}"/><Grasp target="{p}"/>'
BOXES = {'box_left': (0.28, 0.30, 0.0), 'box_right': (0.28, -0.35, 0.0)}
RED = {'cube_red': CUBES['cube_red']}


class Sensor:
    """Publishes /safety/intrusion at 50 Hz, unless silent."""

    def __init__(self, node):
        self.pub, self.active, self.silent = node.create_publisher(Bool, '/safety/intrusion', 10), False, False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while rclpy.ok():
            if not self.silent:
                self.pub.publish(Bool(data=self.active))
            time.sleep(0.02)


@pytest.fixture(scope='module')
def session():
    rclpy.init()
    h = Harness()
    h.sensor = Sensor(h.node)
    h.start('extended_nodes:=true')
    time.sleep(0.5)
    yield h
    h.stop()
    h.ex.shutdown()
    rclpy.shutdown()


@pytest.fixture
def h(session):
    session.mock.reset()
    session.sensor.active = session.sensor.silent = False
    time.sleep(0.1)
    yield session
    wait(lambda: session.mock.busy == 0, what='mock to be idle')
    assert session.mock.violations == []


def test_old_trees_run_and_new_nodes_are_described(h):
    assert h.run(CLEAR)[0].success
    d = json.loads(h.call(h.describe_cli, DescribeNodes.Request()).nodes_json)
    assert {'BoxPose', 'MoveVia', 'AreaClear'} <= {n['name'] for n in d['nodes']}
    assert 'PauseUnlessClear' in {n['name'] for n in d['standard_nodes']}
    assert 'only' in [p['name'] for n in d['nodes'] if n['name'] == 'NextCube' for p in n['ports']]


def sort_tree(names, box):
    return (f'<KeepRunningUntilFailure><Sequence><NextCube only="{names}" cube="{{c}}" pose="{{p}}"/>{PICK}'
            f'<Carry/><BoxPose box="{box}" pose="{{t}}"/><PlaceAt target="{{t}}"/><MarkDone cube="{{c}}"/>'
            '</Sequence></KeepRunningUntilFailure>')


def test_sorting_into_two_boxes(h):
    h.mock.reset(boxes=BOXES)
    xml = body(f'<Sequence>{L}<Inverter>{sort_tree("cube_blue; cube_red", "box_left")}</Inverter>'
               f'<HasNextCube only="cube_green"/><Inverter><HasNextCube only="cube_red"/></Inverter>'
               f'<Inverter>{sort_tree("", "box_right")}</Inverter>{L}</Sequence>')
    r, _ = h.run(xml)
    assert r.success, r.failure_code
    assert h.mock.placed == {'cube_red': 'box_left', 'cube_blue': 'box_left', 'cube_green': 'box_right',
                             'cube_yellow': 'box_right'}


def test_unknown_box(h):
    r, ev = h.run(body(f'<Sequence>{L}<BoxPose box="box_left" pose="{{t}}"/></Sequence>'))
    assert r.failure_code == 'box_not_seen'


def test_move_via_lifts_first_and_counts_as_a_skill(h):
    h.mock.reset(cubes=RED)
    r, ev = h.run(body(f'<Sequence>{L}<NextCube cube="{{c}}" pose="{{p}}"/>{PICK}<MoveVia x="0.41" y="-0.1"/>'
                       '<Carry/><PlaceAt target="{b}"/><Home/><LocateObjects box_pose="{b}"/></Sequence>'))
    assert r.success
    g = dict(h.mock.goals)['move_to']
    assert (g.target.position.x, g.target.position.y, g.target.position.z) == (0.41, -0.1, 0.15) and g.value == 0.12
    assert [e['sim_duration'] for e in ev if e.get('skill') == 'move_to'] == [SIM_DURATION]


ONE = body(f'<PauseUnlessClear><Sequence>{L}<NextCube cube="{{c}}" pose="{{p}}"/>{PICK}<Carry/>'
           '<Fallback><ReplaySegment recording="drop"/><PlaceAt target="{b}"/></Fallback>'
           f'<MarkDone cube="{{c}}"/>{L}</Sequence></PauseUnlessClear>')


@pytest.mark.parametrize('skill', ['approach', 'grasp', 'carry', 'place_at'])
def test_pause_stops_the_skill_and_goes_on_with_it(h, skill):
    h.mock.reset({skill: ['hang']}, cubes=RED)
    handle = h.send(ONE)
    wait(lambda: h.mock.goals and h.mock.goals[-1][0] == skill, what=skill)
    t = time.monotonic()
    h.sensor.active = True
    wait(lambda: h.mock.cancelled == [skill], what='the stop')
    assert time.monotonic() - t < 0.5
    n = len(h.mock.goals)
    time.sleep(0.5)
    assert len(h.mock.goals) == n  # nothing moves during the intrusion
    h.sensor.active = False
    r, ev = h.finish(handle)
    assert r.success and h.mock.in_box == ['cube_red']
    assert h.mock.names().count(skill) == 2 and h.mock.names().count('locate') == 2
    done = [e for e in ev if e.get('skill') == skill]
    assert len(done) == 1 and done[0]['sim_duration'] == 2 * SIM_DURATION  # both parts count as motion
    safety = [e for e in ev if e['node'] == '_safety']
    assert [e['to'] for e in safety] == ['RUNNING', 'SUCCESS'] and all('owner_uid' in e for e in safety)


def test_pause_after_the_release_does_not_place_again(h):
    h.mock.reset({'replay': ['hang_released']}, cubes=RED, recordings=['drop'])
    handle = h.send(ONE)
    wait(lambda: h.mock.goals and h.mock.goals[-1][0] == 'replay', what='replay')
    h.sensor.active = True
    wait(lambda: h.mock.cancelled == ['replay'], what='the stop')
    h.sensor.active = False
    r, _ = h.finish(handle)
    assert r.success and h.mock.names().count('replay') == 1 and 'place_at' not in h.mock.names()


def test_interrupted_replay_falls_back_to_a_planned_place(h):
    h.mock.reset({'replay': ['hang']}, cubes=RED, recordings=['drop'])
    handle = h.send(ONE)
    wait(lambda: h.mock.goals and h.mock.goals[-1][0] == 'replay', what='replay')
    h.sensor.active = True
    wait(lambda: h.mock.cancelled == ['replay'], what='the stop')
    h.sensor.active = False
    assert h.finish(handle)[0].success and h.mock.names().count('place_at') == 1
    assert ('replay', 'bad_start') in h.mock.calls


def test_no_skill_starts_while_the_area_is_entered(h):
    h.sensor.active = True
    time.sleep(0.1)
    handle = h.send(ONE)
    time.sleep(0.4)
    assert h.mock.goals == []
    h.sensor.active = False
    assert h.finish(handle)[0].failure_code in ('', 'cubes_remaining')


def test_silent_sensor_is_unsafe_and_ends_the_run(h):
    h.sensor.silent = True
    time.sleep(1.2)
    r, _ = h.run(ONE, max_idle_s=0.5)
    assert r.failure_code == 'no_progress' and h.mock.goals == []


def test_long_intrusion_is_not_a_stuck_tree(h):
    h.mock.reset(cubes=RED)
    h.sensor.active = True
    time.sleep(0.1)
    handle = h.send(ONE, max_idle_s=0.4)
    time.sleep(1.0)
    h.sensor.active = False
    assert h.finish(handle)[0].success


def test_reactive_condition_cancels_instead(h):
    h.mock.reset({'approach': ['hang']}, cubes=RED)
    handle = h.send(body('<ReactiveSequence><AreaClear/><Sequence>' + L + '<NextCube cube="{c}" pose="{p}"/>' +
                         PICK + '</Sequence></ReactiveSequence>'))
    wait(lambda: h.mock.goals and h.mock.goals[-1][0] == 'approach', what='approach')
    h.sensor.active = True
    r, _ = h.finish(handle)
    assert not r.success and h.mock.cancelled == ['approach'] and 'grasp' not in h.mock.names()
