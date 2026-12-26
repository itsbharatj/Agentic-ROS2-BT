"""End-to-end tests: the real bt_executor binary against the mock skills."""
import json
import os
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault('ROS_DOMAIN_ID', '12')
PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / 'scripts'))

import pytest  # noqa: E402
import rclpy  # noqa: E402
from action_msgs.msg import GoalStatus  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from agentic_bt_interfaces.action import ExecuteTree  # noqa: E402
from agentic_bt_interfaces.srv import DescribeNodes, ValidateTree  # noqa: E402
from mock_skills import CUBES, PLAN_WALL_S, SIM_DURATION, MockSkills  # noqa: E402

CLEAR = (PKG / 'trees/clear_table.xml').read_text()
TYPICAL = (PKG / 'trees/typical.xml').read_text()
RED = {'cube_red': CUBES['cube_red']}


def wait(cond, timeout=10.0, what='condition'):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, f'timed out waiting for {what}'
        time.sleep(0.01)


def body(xml):
    return f'<root BTCPP_format="4"><BehaviorTree ID="T">{xml}</BehaviorTree></root>'


class Harness:
    def __init__(self):
        self.node = rclpy.create_node('bt_test')
        self.mock = MockSkills()
        self.ex = MultiThreadedExecutor(8)
        self.ex.add_node(self.node)
        self.ex.add_node(self.mock)
        self.client = ActionClient(self.node, ExecuteTree, '/bt/execute')
        self.validate_cli = self.node.create_client(ValidateTree, '/bt/validate')
        self.describe_cli = self.node.create_client(DescribeNodes, '/bt/describe')
        self.topic = []
        self.node.create_subscription(String, '/bt/events',
                                      lambda m: self.topic.append(json.loads(m.data)), 1000)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.proc = None

    def _spin(self):
        try:
            self.ex.spin()
        except ExternalShutdownException:
            pass

    def start(self, *params):
        exe = os.environ.get('BT_EXECUTOR_BIN')
        if not exe:
            from ament_index_python.packages import get_package_prefix
            exe = get_package_prefix('bt_executor') + '/lib/bt_executor/bt_executor'
        cmd = [exe] + (['--ros-args'] if params else [])
        for p in params:
            cmd += ['-p', p]
        self.proc = subprocess.Popen(cmd)
        wait(self.client.server_is_ready, 15, 'bt_executor')
        wait(self.validate_cli.service_is_ready, 15, 'validate')
        wait(self.describe_cli.service_is_ready, 15, 'describe')
        wait(lambda: self.node.count_publishers('/bt/events') == 1, 15, 'events publisher')

    def stop(self):
        self.proc.send_signal(signal.SIGINT)
        self.proc.wait(10)
        wait(lambda: not self.client.server_is_ready(), 10, 'bt_executor to go away')

    def send(self, xml, **context):
        self.topic.clear()
        fut = self.client.send_goal_async(
            ExecuteTree.Goal(tree_xml=xml, context_json=json.dumps(context) if context else ''))
        wait(fut.done, what='goal response')
        return fut.result()

    def finish(self, handle, timeout=20):
        fut = handle.get_result_async()
        wait(fut.done, timeout, 'result')
        self.status = fut.result().status
        r = fut.result().result
        return r, json.loads(r.events_json)

    def run(self, xml, timeout=20, **context):
        return self.finish(self.send(xml, **context), timeout)

    def call(self, cli, req):
        fut = cli.call_async(req)
        wait(fut.done, what='service')
        return fut.result()

    def validate(self, xml):
        r = self.call(self.validate_cli, ValidateTree.Request(tree_xml=xml))
        assert r.valid == (not r.errors)
        return list(r.errors)


@pytest.fixture(scope='module')
def session():
    rclpy.init()
    h = Harness()
    h.start()
    yield h
    h.stop()
    h.ex.shutdown()
    rclpy.shutdown()


@pytest.fixture
def h(session):
    session.mock.reset()
    yield session
    wait(lambda: session.mock.busy == 0, what='mock to be idle')
    assert session.mock.violations == []


# ---- runs

@pytest.mark.parametrize('xml', [CLEAR, TYPICAL], ids=['clear_table', 'typical'])
def test_happy_path_records_then_replays(h, xml):
    r, ev = h.run(xml)
    assert r.success and r.failure_code == '' and h.status == GoalStatus.STATUS_SUCCEEDED
    assert sorted(h.mock.in_box) == sorted(CUBES)
    n = h.mock.names()
    assert n.count('locate') == 2 and n.count('place_at') == 1 and n.count('replay') == 4
    assert h.mock.calls.count(('replay', 'no_recording')) == 1
    # Second run in the same environment: only replays.
    h.mock.reset(recordings=['drop'])
    r, _ = h.run(xml)
    assert r.success and h.mock.names().count('place_at') == 0
    assert h.mock.names().count('replay') == 4


def test_place_goal_and_locate_format(h):
    h.mock.reset(cubes=RED)
    assert h.run(CLEAR)[0].success
    goals = dict(h.mock.goals)
    p, g = goals['place_at'], goals['grasp'].target.position
    assert (p.target.position.x, p.target.position.y) == (0.30, 0.27)
    assert p.target.position.z == pytest.approx(0.12) and p.record_as == 'drop'
    assert (g.x, g.y, g.z) == (0.26, -0.20, 0.02)


def test_skill_fields_in_events(h):
    h.mock.reset({'grasp': ['missed_grasp']}, cubes=RED)
    r, ev = h.run(CLEAR)
    assert r.success
    skill_ev = [e for e in ev if 'skill' in e]
    # One entry per executed skill, in order, so that summing them gives the motion time.
    assert [(e['skill'], e['failure_code']) for e in skill_ev] == \
        [c for c in h.mock.calls if c[0] != 'locate']
    for e in skill_ev:
        assert e['success'] == (e['failure_code'] == '')
        assert e['sim_duration'] == SIM_DURATION and e['plan_wall_s'] == PLAN_WALL_S
        assert e['to'] == ('SUCCESS' if e['success'] else 'FAILURE')
        if e['skill'] != 'home':
            assert e['cube'] == 'cube_red'
    for e in ev:
        assert {'t', 'node', 'name', 'from', 'to'} <= set(e)
    # Late messages of the previous test may come first, so compare the tail.
    wait(lambda: h.topic[-1:] == ev[-1:], what='the last event on /bt/events')
    assert h.topic[-len(ev):] == ev


def tree_nodes(xml):
    """[(type, name, path)] in document order with SubTrees expanded; uid = index + 1."""
    root = ET.fromstring(xml)
    trees = {t.get('ID'): t for t in root.iter('BehaviorTree')}
    out = []

    def walk(e, prefix, position):
        kind = e.get('ID') if e.tag in ('Action', 'Condition', 'Control', 'Decorator') else e.tag
        path = f'{prefix}{kind}[{position}]'
        out.append((kind, e.get('name') or (e.get('ID') if kind == 'SubTree' else kind), path))
        for i, c in enumerate(trees[e.get('ID')] if kind == 'SubTree' else e):
            walk(c, path + '/', i + 1)
    walk(trees[root.get('main_tree_to_execute') or next(iter(trees))][0], '', 1)
    return out


SUBTREES = ('<root BTCPP_format="4" main_tree_to_execute="M">'
            '<BehaviorTree ID="S"><Sequence><!-- c --><Action ID="Home"/><AlwaysSuccess/>'
            '<AlwaysSuccess/></Sequence></BehaviorTree>'
            '<BehaviorTree ID="M"><Sequence><SubTree ID="S"/><AlwaysSuccess/>'
            '<SubTree ID="S" name="again"/><LocateObjects box_pose="{b}"/></Sequence>'
            '</BehaviorTree></root>')


@pytest.mark.parametrize('xml', [CLEAR, TYPICAL, SUBTREES], ids=['clear', 'typical', 'subtrees'])
def test_uid_and_path_locate_the_node(h, xml):
    h.mock.reset({'place_at': ['no_plan']}, cubes={} if xml == SUBTREES else CUBES)
    r, ev = h.run(xml)
    assert r.success
    nodes, seen, state = tree_nodes(xml), set(), {}
    for e in ev:
        if e['node'] == '_run' or e.get('auto'):
            assert 'uid' not in e and 'path' not in e
            assert e['node'] == '_run' or nodes[e['owner_uid'] - 1][0] in ('Home', 'Approach')
            continue
        assert nodes[e['uid'] - 1] == (e['node'], e['name'], e['path'])
        # Following one uid gives a gapless history, so events are never credited to a twin.
        assert e['from'] == state.get(e['uid'], 'IDLE')
        state[e['uid']] = e['to']
        seen.add(e['uid'])
    assert seen == set(range(1, len(nodes) + 1))
    wait(lambda: h.topic[-1:] == ev[-1:], what='the last event on /bt/events')
    assert h.topic[-len(ev):] == ev


def test_missed_grasp_then_retry(h):
    h.mock.reset({'grasp': ['missed_grasp']})
    r, _ = h.run(CLEAR)
    assert r.success and h.mock.names().count('grasp') == 5
    assert h.mock.names().count('locate') == 2


def test_failed_cube_is_found_by_next_look(h):
    h.mock.reset({'grasp': ['missed_grasp']})
    r, ev = h.run(TYPICAL)
    assert r.success and h.mock.names().count('locate') == 3
    assert len(ev[-1]['failed']) == 1 and len(ev[-1]['done']) == 4


@pytest.mark.parametrize('skill', ['carry', 'replay'])
def test_dropped_cube(h, skill):
    h.mock.reset({skill: ['dropped']}, recordings=['drop'])
    r, ev = h.run(CLEAR)
    assert r.success and h.mock.names().count('locate') == 3
    # Nothing is held any more, so there must be no place attempt or put-back.
    assert 'place_at' not in h.mock.names()
    assert [e['failure_code'] for e in ev if e['node'] == 'RecordFailure' and 'cube' in e] == \
        ['dropped']


@pytest.mark.parametrize('xml', [CLEAR, TYPICAL], ids=['clear_table', 'typical'])
def test_place_fails_while_holding_puts_cube_back(h, xml):
    h.mock.reset({'place_at': ['no_plan']})
    r, ev = h.run(xml)
    assert r.success and sorted(h.mock.in_box) == sorted(CUBES)
    auto = [e for e in ev if e.get('auto') and e['name'] == 'auto_put_back']
    assert [e['to'] for e in auto] == ['RUNNING', 'SUCCESS']
    assert auto[-1]['skill'] == 'place_at'


def test_permanent_failure_ends_within_looks(h):
    red = CUBES['cube_red']
    h.mock.reset({'grasp': lambda g: 'missed_grasp'
                  if abs(g.target.position.y - red[1]) < 0.01 else ''})
    r, ev = h.run(TYPICAL)
    assert not r.success and r.failure_code == 'max_looks'
    assert h.mock.names().count('locate') == 4 and len(h.mock.in_box) == 3
    h.mock.reset({'grasp': lambda g: 'missed_grasp'})
    r, _ = h.run(CLEAR, max_looks=2)
    assert r.failure_code == 'max_looks' and h.mock.names().count('locate') == 2


def test_locate_failures(h):
    h.mock.reset({'locate': ['fail', '{"cubes": [{"name": "a"}]}', '']})
    r, ev = h.run(CLEAR)
    assert r.success and ev[-1]['looks'] == 4
    codes = [e.get('failure_code') for e in ev if e['node'] == 'LocateObjects'
             and e['to'] == 'FAILURE']
    assert codes == ['locate_failed', 'bad_objects']


def test_look_without_home_goes_home_first(h):
    xml = body('<Sequence><LocateObjects box_pose="{b}"/>'
               '<NextCube cube="{c}" pose="{p}"/><Approach target="{p}"/>'
               '<LocateObjects box_pose="{b}"/></Sequence>')
    r, _ = h.run(xml)
    assert h.mock.names() == ['home', 'locate', 'approach', 'home', 'locate']
    assert r.failure_code == 'cubes_remaining'


def test_success_needs_a_final_look(h):
    h.mock.reset(cubes=RED)
    xml = body('<Sequence><Home/><LocateObjects box_pose="{b}"/><NextCube cube="{c}" pose="{p}"/>'
               '<Approach target="{p}"/><Grasp target="{p}"/><Carry/><PlaceAt target="{b}"/>'
               '</Sequence>')
    r, _ = h.run(xml)
    assert h.mock.in_box == ['cube_red'] and not r.success


def test_cancel_stops_the_skill(h):
    h.mock.reset({'approach': ['hang']})
    handle = h.send(CLEAR)
    wait(lambda: any(s == 'approach' for s, _ in h.mock.goals), what='approach')
    t = time.monotonic()
    handle.cancel_goal_async()
    r, ev = h.finish(handle, 5)
    assert time.monotonic() - t < 2
    assert h.status == GoalStatus.STATUS_CANCELED and r.failure_code == 'canceled'
    assert h.mock.cancelled == ['approach'] and h.mock.names()[-1] == 'approach'
    h.mock.reset()
    assert h.run(CLEAR)[0].success  # usable again


def test_skill_timeout_then_recovers(h):
    h.mock.reset({'approach': ['hang']}, cubes=RED)
    r, ev = h.run(CLEAR, skill_timeout_s=0.5)
    assert r.success and h.mock.cancelled == ['approach']
    assert [e['failure_code'] for e in ev if e.get('skill') == 'approach'] == ['timeout', '']


def test_timeout_decorator_halts_the_skill(h):
    h.mock.reset({'home': ['hang']})
    r, _ = h.run(body('<Sequence><ForceSuccess><Timeout msec="200"><Home/></Timeout></ForceSuccess>'
                      '<LocateObjects box_pose="{b}"/></Sequence>'))
    assert h.mock.cancelled == ['home'] and h.mock.names() == ['home', 'home', 'locate']


def test_second_goal_is_rejected(h):
    h.mock.reset({'home': ['hang']})
    first = h.send(CLEAR)
    assert first.accepted and not h.send(CLEAR).accepted
    first.cancel_goal_async()
    h.finish(first)


@pytest.mark.parametrize('xml,ctx,code', [
    ('<Fallback><Repeat num_cycles="-1"><Repeat num_cycles="-1"><AlwaysSuccess/></Repeat></Repeat>'
     '<LocateObjects box_pose="{b}"/></Fallback>', {'max_idle_s': 0.5}, 'no_progress'),
    ('<Sequence><Repeat num_cycles="-1"><Home/></Repeat><LocateObjects box_pose="{b}"/></Sequence>',
     {'max_skill_calls': 5}, 'max_skill_calls'),
    ('<Sequence><Repeat num_cycles="-1"><Home/></Repeat><LocateObjects box_pose="{b}"/></Sequence>',
     {'max_duration_s': 0.5}, 'time_limit'),
    ('<Repeat num_cycles="-1"><LocateObjects box_pose="{b}"/></Repeat>', {}, 'max_looks'),
], ids=['instant_nodes', 'skills', 'time', 'looks'])
def test_endless_loops_end(h, xml, ctx, code):
    r, _ = h.run(body(xml), **ctx)
    assert not r.success and r.failure_code == code


def test_bad_context_and_invalid_tree(h):
    for ctx in ('{', '[]', '{"max_looks": 0}', '{"max_looks": "4"}'):
        fut = h.client.send_goal_async(ExecuteTree.Goal(tree_xml=CLEAR, context_json=ctx))
        wait(fut.done)
        assert h.finish(fut.result())[0].failure_code == 'bad_context'
    r, ev = h.run(body('<Dance/>'))
    assert r.failure_code == 'invalid_tree' and 'Dance' in ev[-1]['errors'][0]
    assert h.mock.calls == []


# ---- validation

L = '<LocateObjects box_pose="{b}"/>'
INVALID = {
    'malformed': ('<root BTCPP_format="4"><BehaviorTree ID="T"><Sequence></BehaviorTree></root>',
                  'Malformed XML near line 1'),
    'empty': ('', 'Malformed'),
    'prose': ('Here is your tree', 'Malformed'),
    'wrong_root': ('<BehaviorTree ID="T"><Home/></BehaviorTree>', 'outermost element'),
    'unknown_node': (body(f'<Sequence>{L}<Aproach target="1;2;3;0"/></Sequence>'),
                     'did you mean <Approach>'),
    'missing_port': (body(f'<Sequence>{L}<Grasp/></Sequence>'), "missing required port 'target'"),
    'name_as_recording': (body(f'<Sequence>{L}<ReplaySegment name="drop"/></Sequence>'),
                          'use recording="drop"'),
    'unknown_port': (body(f'<Sequence>{L}<Home speed="2"/></Sequence>'), "no port 'speed'"),
    'include': ('<root BTCPP_format="4"><include path="/etc/passwd"/><BehaviorTree ID="T">'
                f'{L}</BehaviorTree></root>', '<include> is not allowed'),
    'script': (body(f'<Sequence>{L}<Script code="a:=1"/></Sequence>'), '<Script> is not allowed'),
    'script_attr': (body(f'<Sequence>{L}<Home _skipIf="true"/></Sequence>'),
                    '_skipIf is not allowed'),
    'unwritten': (body(f'<Sequence>{L}<Grasp target="{{cube_pose}}"/></Sequence>'),
                  'which no node writes'),
    'wrong_type': (body(f'<Sequence>{L}<MarkDone cube="{{b}}"/></Sequence>'), 'different type'),
    'bad_literal': (body(f'<RetryUntilSuccessful num_attempts="many">{L}</RetryUntilSuccessful>'),
                    'bad value "many"'),
    'path_recording': (body(f'<Sequence>{L}<ReplaySegment recording="../x"/></Sequence>'),
                       'may only use letters'),
    'two_children': (body(f'<Inverter>{L}<Home/></Inverter>'), 'exactly 1 children'),
    'empty_sequence': (body(f'<Fallback>{L}<Sequence/></Fallback>'), 'at least 1'),
    'leaf_with_child': (body(f'<Home>{L}</Home>'), 'exactly 0 children'),
    'parallel_arm': (body(f'<Parallel>{L}<Home/></Parallel>'), 'only one arm action'),
    'recursive': (body(f'<Sequence>{L}<SubTree ID="T"/></Sequence>'), 'contains itself'),
    'no_look': (body('<Home/>'), 'never runs LocateObjects'),
}


@pytest.mark.parametrize('key', INVALID)
def test_invalid_trees(h, key):
    xml, expected = INVALID[key]
    errors = h.validate(xml)
    assert any(expected in e for e in errors), errors


def test_all_errors_reported_at_once(h):
    errors = h.validate(body('<Sequence>\n<Pick/>\n<Grasp/>\n<Script code="x"/></Sequence>'))
    assert [e[:7] for e in errors[:3]] == ['Line 2:', 'Line 3:', 'Line 4:']


def test_valid_variants(h):
    for f in (PKG / 'trees').glob('*.xml'):
        assert h.validate(f.read_text()) == [], f
    sub = ('<root BTCPP_format="4" main_tree_to_execute="M"><BehaviorTree ID="M"><Sequence>' + L +
           '<NextCube cube="{c}" pose="{p}"/><SubTree ID="S" where="{p}"/></Sequence>'
           '</BehaviorTree><BehaviorTree ID="S"><Approach target="{where}"/></BehaviorTree></root>')
    assert h.validate(sub) == []
    r, _ = h.run(sub)
    assert h.mock.names() == ['home', 'locate', 'approach']
    assert h.validate(body(f'<Sequence><Action ID="Home"/>{L}</Sequence>')) == []


def test_describe(h):
    d = json.loads(h.call(h.describe_cli, DescribeNodes.Request()).nodes_json)
    assert {n['name'] for n in d['nodes']} == {
        'LocateObjects', 'HasNextCube', 'NextCube', 'Home', 'Approach', 'Grasp', 'Carry',
        'PlaceAt', 'ReplaySegment', 'MarkDone', 'RecordFailure'}
    assert h.validate(d['example_tree']) == []
    assert len(json.dumps(d)) < 12000


# ---- other executor processes; keep last

@pytest.mark.parametrize('omit,code', [('grasp', 'server_unavailable'),
                                       ('locate', 'server_unavailable'), ('replay', '')])
def test_missing_server(session, omit, code):
    h = session
    h.stop()
    mock = MockSkills(ns='/m_' + omit, omit=[omit], name='mock_' + omit)
    h.ex.add_node(mock)
    try:
        h.start(f'skills_ns:=/m_{omit}/skills', f'locate_service:=/m_{omit}/agent/locate')
        t = time.monotonic()
        r, ev = h.run(CLEAR, server_timeout_s=1.0)
        assert r.failure_code == code and r.success == (code == '')
        assert time.monotonic() - t < 10
        if code:
            assert omit in ev[-1]['message']
        assert mock.violations == []
    finally:
        h.ex.remove_node(mock)


def test_sigint_cancels_the_running_skill(session):
    h = session
    h.stop()
    h.start()
    h.mock.reset({'home': ['hang']})
    h.send(CLEAR)
    wait(lambda: h.mock.goals, what='home')
    h.proc.send_signal(signal.SIGINT)
    assert h.proc.wait(10) == 0
    wait(lambda: h.mock.cancelled == ['home'], what='cancel')
    h.start()
