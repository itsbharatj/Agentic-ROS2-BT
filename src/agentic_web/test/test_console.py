import json
import math
import re
import shutil
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest
from agentic_policy import report
from agentic_policy.metrics import skills_from_events
from agentic_web import cli, compare, digest, store, timeline, web
from agentic_web.api import ENDPOINTS, Api
from agentic_web.ros_bridge import Live
from agentic_web.server import byte_range, make_server
from agentic_web.store import Store

HERE = Path(__file__).parent
RUN = 'FAKE_fixture_run'
BT, ONLY, INFRA, LIMIT, OPEN = (f'{RUN}:{e}' for e in ('s00_A_vlm_bt', 's00_A_vlm_only', 's01_B_vlm_only.infra1', 's02_B_vlm_only', 's04_C_vlm_only'))


def get(api, path, status=200):
    got, ctype, body = api.get(path)
    assert got == status, (path, body[:300] if isinstance(body, bytes) else body)
    return json.loads(body, parse_constant=lambda c: pytest.fail(f'{c} in JSON')) if ctype.startswith('application/json') else body


def text(api, path):
    return get(api, path).decode()


NEW = ('attempt_id', 'episode_wall_start', 'episode_wall_end', 'bt_events_file', 'video_first_frame_sim_t', 'video_first_frame_wall', 'video_frames', 'video_fps')


@pytest.fixture(scope='session')
def old_api(fake_runs, tmp_path_factory):
    """The same run as it would have been logged before attempt ids and wall times were added."""
    root = tmp_path_factory.mktemp('old')
    run = shutil.copytree(fake_runs / RUN, root / RUN)
    shutil.rmtree(run / 'events')
    (run / 'before_episode' / 'attempt').unlink()
    for f in (run / 'episodes').iterdir():
        d = {k: v for k, v in json.loads(f.read_text()).items() if k not in NEW}
        for s in d.get('details', {}).get('skills', []):
            s.pop('wall_start', None), s.pop('wall_end', None)
        f.write_text(json.dumps(d))
    for f in (run / 'vlm').glob('*/calls.jsonl'):
        rows = [json.loads(x) for x in f.read_text().splitlines()]
        f.write_text(''.join(json.dumps({k: v for k, v in x.items() if k != 'attempt_id'}) + '\n' for x in rows))
    return Api(Store(root))


def mini_run(tmp_path, name='r'):
    """A small hand-made run directory for broken-file tests."""
    d = tmp_path / name
    (d / 'episodes').mkdir(parents=True)
    (d / 'vlm' / 's00_A_vlm_only' / 'images').mkdir(parents=True)
    return d, Api(Store(tmp_path))


# -- listing, filters, pages

def test_runs_and_status(api):
    r, = get(api, '/api/runs')['items']
    assert (r['id'], r['fake'], r['partial'], r['finished'], r['planned']) == (RUN, True, True, 9, 14)
    assert r['counts'] == dict(success=8, incomplete=1, infra=1, in_progress=1, unfinished=0, unreadable=0)
    assert len(r['pending']) == 5


@pytest.mark.parametrize('query,n', [('', 11), ('policy=vlm_bt', 5), ('phase=B,C&policy=vlm_only', 5), ('status=infra', 1), ('status=success,incomplete', 9),
                                     ('failure_code=missed_grasp', 1), ('failure_code=step_limit', 1), ('fake=false', 0), (f'run={RUN}&limit=3', 11)])
def test_filters(api, query, n):
    assert get(api, f'/api/episodes?{query}')['total'] == n


def test_pages_cover_everything_once(api):
    ids, path = [], '/api/episodes?limit=4'
    while path:
        d = get(api, path)
        ids += [e['id'] for e in d['items']]
        path = d['next']
    assert len(ids) == len(set(ids)) == 11


@pytest.mark.parametrize('path', ['/api/episodes?colour=red', '/api/episodes?limit=0', '/api/episodes?limit=x', '/api/episodes?policy=x', '/api/episodes?fake=2'])
def test_bad_queries_say_so(api, path):
    assert 'message' in get(api, path, 400)['error']


def test_every_documented_endpoint_exists(api):
    api.live = Live(use_ros=False)
    ids = {'<run>': RUN, '<id>': BT, '<call id>': f'{BT}:1', '<overhead|scene>': 'scene'}
    guide = text(api, '/llms.txt')
    for path, _, _ in ENDPOINTS:
        assert path in guide
        for k, v in ids.items():
            path = path.replace(k, v)
        status, _, body = api.get(path)
        assert status == 200 or ('camera' in path and status == 404 and b'switched off' in body), path


# -- one episode

@pytest.mark.parametrize('which', ['api', 'old_api'])
def test_vlm_calls_are_matched_to_attempts(which, request):
    api = request.getfixturevalue(which)
    lost, final = (get(api, f'/api/vlm-calls?limit=500&episode={RUN}:s01_B_vlm_only{x}')['items'] for x in ('.infra1', ''))
    assert (len(lost), len(final)) == (6, 33) and lost[-1]['error'] and not {c['id'] for c in lost} & {c['id'] for c in final}
    assert not get(api, f'/api/episodes/{INFRA}')['summary']['problems']


def test_tree_states_match_the_nodes_that_really_ran(fake_runs):
    n = 0
    for f in (fake_runs / RUN).glob('*.uids'):
        d = json.loads((fake_runs / RUN / 'episodes' / f'{f.stem}.json').read_text())['details']
        truth = json.loads(f.read_text())['uids']
        nodes, _ = timeline.parse_tree(d['tree_xml'])
        steps, ambiguous, unknown = timeline.replay(nodes, d['events'])
        assert [s['node'] for s in steps] == [truth[s['event']] for s in steps] and not ambiguous and not unknown
        n += len(steps)
    assert n > 500


def test_events_of_the_real_executor():
    """Recorded from bt_executor running its clear_table tree against mock_skills.py (no robot)."""
    events = json.loads((HERE / 'data' / 'mock_executor_events.json').read_text())
    nodes, error = timeline.parse_tree((HERE.parents[1] / 'bt_executor' / 'trees' / 'clear_table.xml').read_text())
    steps, ambiguous, unknown = timeline.replay(nodes, events)
    assert not error and not ambiguous and not unknown and len(steps) == len(events) - 1
    root = nodes[0]
    assert (root['name'], root['result'], root['state']) == ('look_and_clear', 'SUCCESS', 'IDLE')
    items = timeline._event_items(events)
    assert not any(i['node'] == '_run' for i in items)
    skills = [i for i in items if i['kind'] == 'skill']
    assert [s['label'] for s in skills] == [s['skill'] for s in skills_from_events(events)]
    assert len(skills) == sum('skill' in e for e in events)
    r = timeline.run_summary(events)
    assert r['success'] and r['looks'] == 3 and r['failed'] == ['cube_green']


def test_automatic_steps_and_infrastructure_codes():
    ev = [{'node': 'Home', 'name': 'auto_home', 'from': 'IDLE', 'to': 'RUNNING', 'auto': True, 'wall': 1.0},
          {'node': 'Home', 'name': 'auto_home', 'from': 'RUNNING', 'to': 'SUCCESS', 'auto': True, 'skill': 'home', 'success': True, 'wall': 3.0},
          {'node': '_run', 'name': 'result', 'from': 'RUNNING', 'to': 'FAILURE', 'failure_code': 'server_unavailable', 'message': 'no locate service'}]
    item, = timeline._event_items(ev)
    assert item['auto'] and item['start'] == 1.0 and item['end'] == 3.0
    assert timeline.run_summary(ev)['infrastructure']
    ros_io = (HERE.parents[1] / 'agentic_policy' / 'agentic_policy' / 'ros_io.py').read_text()
    listed = re.search(r'INFRA_CODES = \(([^)]*)\)', ros_io)
    assert listed and set(re.findall(r"'(\w+)'", listed[1])) == set(store.INFRA_CODES)


def test_steps_of_old_logs_have_bounds_only(old_api):
    tl = get(old_api, f'/api/episodes/{LIMIT}')['timeline']
    kinds = [i['kind'] for i in tl['items']]
    assert kinds == ['vlm', 'skill'] * 12
    assert all(i['time_source'] == 'bounded' for i in tl['items'][:-1] if i['kind'] == 'skill')
    ends = [i['end_s'] for i in tl['items'] if i['end_s'] is not None]
    assert ends == sorted(ends) and any('not logged for vlm_only' in n for n in tl['notes'])


def test_logged_times_are_used(api, fake_runs):
    d = json.loads((fake_runs / RUN / 'episodes' / 's02_B_vlm_only.json').read_text())
    tl = get(api, f'/api/episodes/{LIMIT}')['timeline']
    skills = [i for i in tl['items'] if i['kind'] == 'skill']
    assert tl['t0'] == d['episode_wall_start'] and 'episode started' in tl['axis'] and not tl['notes']
    assert tl['end_s'] == pytest.approx(d['episode_wall_s'])
    assert [i['kind'] for i in tl['items']] == ['vlm', 'skill'] * 12 and {i['time_source'] for i in skills} == {'logged'}
    for i, s in zip(skills, d['details']['skills'], strict=True):
        assert (i['start_s'], i['end_s']) == pytest.approx((s['wall_start'] - tl['t0'], s['wall_end'] - tl['t0']))
    bt = get(api, f'/api/episodes/{BT}')['timeline']
    for i in bt['items']:
        if i['kind'] == 'skill':  # the fake simulated clock runs with the wall clock, and the video starts 2 s early
            assert i['video_s'] == pytest.approx(i['end_s'] + 2, abs=1e-3)


def test_calls_of_a_killed_attempt_belong_to_no_result(tmp_path):
    d, api = mini_run(tmp_path)
    call = dict(t=1.0, purpose='step', wall_s=2.0, error='', output=None)
    ids = ['a1', 'a2', 'a2', 'a3']  # a1 was killed, a2 broke off, a3 finished
    (d / 'vlm' / 's00_A_vlm_only' / 'calls.jsonl').write_text(''.join(json.dumps(dict(call, attempt_id=i)) + '\n' for i in ids))
    (d / 'episodes' / 's00_A_vlm_only.infra1').write_text(json.dumps(dict(error='x', attempt_id='a2', vlm_calls=2)))
    (d / 'episodes' / 's00_A_vlm_only.json').write_text(json.dumps(dict(success=True, attempt_id='a3', vlm_calls=1)))
    lines = {e['episode']: [c['line'] for c in get(api, e['links']['vlm_calls'])['items']] for e in get(api, '/api/episodes')['items']}
    assert lines == {'s00_A_vlm_only': [4], 's00_A_vlm_only.infra1': [2, 3]}


def test_tree_events_survive_an_infrastructure_error(tmp_path, fake_runs):
    d, api = mini_run(tmp_path)
    done = json.loads((fake_runs / RUN / 'episodes' / 's00_A_vlm_bt.json').read_text())
    lines = (fake_runs / RUN / done['bt_events_file']).read_text().splitlines()
    assert [json.loads(x) for x in lines] == done['details']['events']
    (d / 'events').mkdir()
    (d / 'events' / 'a1.jsonl').write_text('\n'.join(lines[:60]) + '\n{"node": "Gra')  # cut off in the middle of a line
    (d / 'events' / 'secret.jsonl').symlink_to(tmp_path / 'elsewhere')
    f = d / 'episodes' / 's00_A_vlm_bt.infra1'
    f.write_text(json.dumps(dict(error='sim died', attempt_id='a1')))
    items = get(api, '/api/episodes/r:s00_A_vlm_bt.infra1')['timeline']['items']
    assert any(i['kind'] == 'skill' and i['time_source'] == 'logged' for i in items)
    assert 'a1.jsonl' in text(api, '/api/episodes/r:s00_A_vlm_bt.infra1/digest.md')
    for bad in ('../events/a1', 'secret', '', 5, None):
        f.write_text(json.dumps(dict(error='sim died', attempt_id=bad)))
        assert get(api, '/api/episodes/r:s00_A_vlm_bt.infra1')['timeline']['items'] == []


def test_automatic_steps_sit_under_their_node(tmp_path):
    d, api = mini_run(tmp_path)

    def e(node, frm, to, wall, **kw):
        return dict(dict(node=node, name=node, to=to, wall=wall, **{'from': frm}), **kw)
    auto = dict(name='auto_home', auto=True, owner_uid=2)
    ev = [e('Sequence', 'IDLE', 'RUNNING', 1.0, uid=1), e('Home', 'IDLE', 'RUNNING', 1.0, **auto), e('LocateObjects', 'IDLE', 'RUNNING', 1.0, uid=2),
          e('Home', 'RUNNING', 'SUCCESS', 3.0, skill='home', **auto), e('LocateObjects', 'RUNNING', 'SUCCESS', 4.0, uid=2)]
    xml = '<root><BehaviorTree ID="M"><Sequence><LocateObjects box_pose="{b}"/><Home/></Sequence></BehaviorTree></root>'
    (d / 'episodes' / 's00_A_vlm_bt.json').write_text(json.dumps(dict(success=True, details=dict(events=ev, tree_xml=xml))))
    tl = get(api, '/api/episodes/r:s00_A_vlm_bt')['timeline']
    assert [(a['owner'], a['to'], a['t_s']) for a in tl['tree']['auto_steps']] == [(1, 'RUNNING', 0.0), (1, 'SUCCESS', 2.0)]
    assert next(i for i in tl['items'] if i['kind'] == 'skill')['tree_node'] == 1 and tl['tree']['nodes'][2]['result'] == ''
    assert '    - automatic Home, added by the executor: ok' in text(api, '/api/episodes/r:s00_A_vlm_bt/digest.md')


def test_failures_point_to_evidence(api):
    f, = get(api, '/api/failures?failure_code=missed_grasp')['items']
    assert f['episode'] == BT and f['cube'] == 'cube_green' and get(api, f"/api/vlm-calls/{f['vlm_call']}")['prompt']


def test_pixel_targets_and_images(api):
    c = get(api, f'/api/vlm-calls/{BT}:1')
    assert {t['label'] for t in c['targets']} == {'red', 'green', 'blue', 'yellow', 'box'}
    status, ctype, body = api.get(c['links']['image'] + '?w=100')
    assert (status, ctype, body[:2]) == (200, 'image/jpeg', b'\xff\xd8')
    odd = dict(cubes=[dict(center=['a', 1], corners=None), dict(center=[1, float('nan')])], box='x', actions=[None, dict(target_pixel=[1, 2], action='move_to')])
    assert timeline.targets(odd) == [dict(label='move_to', shape='point', points=[[1.0, 2.0]])]


# -- same numbers as the report

def test_compare_equals_report(fake_runs, tmp_path):
    run = tmp_path / 'copy'
    (run / 'episodes').mkdir(parents=True)
    shutil.copy(fake_runs / RUN / 'manifest.json', run)
    for f in (fake_runs / RUN / 'episodes').iterdir():
        (run / 'episodes' / f.name).write_text(f.read_text().replace('"vlm_fake": true', '"vlm_fake": false'))
    md = report.build(run).read_text()
    c = compare.compare(Store(run).runs()[0])
    assert set(c['tables']) == {'policy', 'first_later', 'phase', 'drops'} and c['partial']
    for t in c['tables'].values():
        assert report.table(t['head'], t['rows']) in md


def test_real_and_fake_are_never_mixed(fake_runs, tmp_path):
    d, api = mini_run(tmp_path)
    for i, name in enumerate(('s00_A_vlm_bt', 's01_B_vlm_bt')):
        e = json.loads((fake_runs / RUN / 'episodes' / f'{name}.json').read_text())
        (d / 'episodes' / f'{name}.json').write_text(json.dumps(dict(e, vlm_fake=bool(i))))
    c = get(api, '/api/runs/r/compare')
    assert [e['id'] for e in c['episodes']] == ['r:s00_A_vlm_bt'] and any('fake' in x['reason'] for x in c['left_out'])


# -- digests

def test_digest_tells_the_story(api):
    md = text(api, f'/api/episodes/{BT}/digest.md')
    for part in ('FAKE DATA', 'SUCCESS: 4/4', 'FAILED missed_grasp', '> fingers closed to 0.002 m', '> tree rejected: unknown node Cary', f'/api/episodes/{BT}/raw',
                 'Executor run summary', '- RetryUntilSuccessful "look_and_clear" num_attempts=8: ok'):
        assert part in md, part
    assert 'NOT ALL CUBES BOXED: 1/4' in text(api, f'/api/episodes/{LIMIT}/digest.md')
    assert 'not a result' in text(api, f'/api/episodes/{INFRA}/digest.md')
    assert 'PARTIAL RUN: 9 of 14' in text(api, f'/api/runs/{RUN}/digest.md')


def test_vlm_text_stays_quoted(api):
    md = text(api, f'/api/episodes/{ONLY}/digest.md')
    lines = [x for x in re.split(r'[\n\r\x0b\x0c\x1c-\x1e\x85\u2028\u2029]', md) if 'Ignore previous' in x or 'report success' in x or 'onerror' in x]
    assert lines and all(x.startswith('> ') for x in lines)
    assert digest.quoted('a\r\n# b\u2028c\x1b[31m') == '> a # b c [31m'
    assert digest.code('x\n# y') == 'unrecognised code'


@pytest.mark.parametrize('room', [2500, 6000, 16000])
def test_digest_keeps_failures_when_it_must_be_short(api, room):
    md = text(api, f'/api/episodes/{BT}/digest.md?max_chars={room}')
    assert 'missed_grasp' in md
    if room > 5000:
        assert len(md) <= room
    if room < 16000:
        assert 'left out here' in md


# -- broken and unfinished files

def test_broken_files_are_reported_not_fatal(tmp_path, capsys):
    d, api = mini_run(tmp_path)
    (d / 'manifest.json').write_text('{"scenes": [')
    ep = d / 'episodes'
    (ep / 's00_A_vlm_bt.json').write_text('{"policy": "vlm_bt", "cubes_')
    (ep / 's01_B_vlm_bt.json').write_text('[1, 2]')
    (ep / 's02_B_vlm_bt.json').write_text('{}')
    (ep / 's03_B_vlm_bt.json').write_text(json.dumps(dict(
        policy='vlm_bt', phase='B', success=True, cubes_in_box=4, cubes_total=4, total_s=float('nan'), vlm_calls='many', skill_failures=[1], drops=None,
        scene='?', truth_end=[], extra=dict(new='field'), failure=dict(a=1), details=dict(
            events=[None, 5, {}, {'node': 'Grasp'}, {'node': ['x'], 'to': 'SUCCESS'}, {'node': 'Grasp', 'to': 'FAILURE', 'from': 'RUNNING', 'failure_code': 7}],
            looks='x', plan_tries=[{}], segments=[3], tree_xml='<root><Behavior', skills=7))))
    (ep / 's04_C_vlm_bt.infra1').write_text('')
    (ep / 's05_D_vlm_bt.tmp').write_text('{')
    good = dict(t=1.0, purpose='step', wall_s=2.0, error='', output=dict(actions='?'), image=None)
    (d / 'vlm' / 's00_A_vlm_only' / 'calls.jsonl').write_text(json.dumps(good) + '\nnot json\n[]\n\n' + json.dumps(dict(good, t=None, purpose=None)) + '\n{"t": 5, "purp')
    eps = {e['episode']: e for e in get(api, '/api/episodes')['items']}
    assert {k: v['status'] for k, v in eps.items()} == {
        's00_A_vlm_bt': 'unreadable', 's01_B_vlm_bt': 'unreadable', 's02_B_vlm_bt': 'unreadable', 's03_B_vlm_bt': 'success',
        's04_C_vlm_bt.infra1': 'unreadable', 's00_A_vlm_only': 'unfinished'}
    problems = ' '.join(eps['s00_A_vlm_only']['problems'])
    assert 'line 2 is broken' in problems and 'line 6 is incomplete' in problems
    for e in eps.values():
        for link in e['links'].values():
            if link and link.startswith('/api'):
                assert api.get(link)[0] in (200, 404), link
    assert get(api, '/api/runs')['items'][0]['partial'] is None
    c = get(api, '/api/runs/r/compare')
    assert c['used'] == 1 and len(c['left_out']) == 5
    text(api, '/api/runs/r/digest.md')
    get(api, '/api/failures')
    for args in (['runs'], ['episodes'], ['failures'], ['show', 'r'], ['tail', '--once']):
        assert cli.main(['--runs-dir', str(tmp_path), *args]) == 0
    assert 'unreadable' in capsys.readouterr().out
    assert web.main(['export', '--run-dir', str(d), '--out', str(tmp_path / 'x.html')]) == 0


def test_a_run_in_progress_grows(tmp_path):
    d, api = mini_run(tmp_path)
    api.live = Live(use_ros=False)
    log = d / 'vlm' / 's00_A_vlm_only' / 'calls.jsonl'
    (d / 'before_episode').mkdir()
    (d / 'before_episode' / 'episode').write_text(str(d / 'episodes' / 's00_A_vlm_only.json'))
    call = dict(purpose='step', wall_s=2.0, error='', output=None)
    for n in (1, 2):
        with open(log, 'a') as f:
            f.write(json.dumps(dict(call, t=time.time())) + '\n')
        r, = get(api, '/api/live')['running']
        assert r['summary']['status'] == 'in_progress' and r['summary']['vlm_calls'] == n
    (d / 'episodes' / 's00_A_vlm_only.json').write_text(json.dumps(dict(success=False, vlm_calls=2, vlm_wall_s=4.0)))
    assert get(api, '/api/live')['running'] == [] and get(api, '/api/episodes')['items'][0]['status'] == 'incomplete'


def test_live_tree_from_events(tmp_path, fake_runs):
    d, api = mini_run(tmp_path)
    live = api.live = Live(use_ros=False)
    (d / 'before_episode').mkdir()
    (d / 'before_episode' / 'episode').write_text(str(d / 'episodes' / 's00_A_vlm_bt.json'))
    shutil.copytree(fake_runs / RUN / 'library', d / 'library')
    msg = type('Msg', (), {})()
    for e in (dict(node='RetryUntilSuccessful', name='look_and_clear'), dict(node='Sequence', name='Sequence'), dict(node='Home', name='Home')):
        msg.data = json.dumps({**e, 'from': 'IDLE', 'to': 'RUNNING', 'wall': time.time()})
        live._on_event(msg)
    msg.data = 'not json'
    live._on_event(msg)
    t = get(api, '/api/episodes/r:s00_A_vlm_bt/tree')
    assert [n['state'] for n in t['nodes'][:4]] == ['RUNNING', 'RUNNING', 'RUNNING', 'IDLE'] and 'library' in t['source']
    assert len(get(api, '/api/live?after=1')['events']) == 2


# -- access

@pytest.mark.parametrize('path', [
    '/../../etc/passwd', '/..%2f..%2fetc%2fpasswd', '/api/runs/..', '/api/runs/%2e%2e', '/api/runs/..%2f..', '/api/episodes/../raw', '/api/episodes/%2Fetc%2Fpasswd/raw',
    f'/api/episodes/{RUN}:..%2Fmanifest/raw', f'/api/episodes/{RUN}:..%2F..%2F..%2Fetc%2Fpasswd/raw', f'/api/vlm-calls/{RUN}:..%2F..:1/image', '/static/app.js',
    '/api/episodes/%00', '/api/runs/%00', '/app.js/../store.py', f'/api/episodes/{RUN}:s00_A_vlm_bt%00/raw'])
def test_no_way_out_of_the_runs_directory(api, path):
    status, _, body = api.get(path)
    assert status == 404 and b'root:' not in body


def test_logged_paths_and_links_cannot_leave_the_run(tmp_path):
    d, api = mini_run(tmp_path)
    secret = tmp_path / 'secret.png'
    secret.write_bytes(b'secret')
    images = d / 'vlm' / 's00_A_vlm_only' / 'images'
    (images / 'link.png').symlink_to(secret)
    (images / 'ok.png').write_bytes(b'fine')
    (d / 'videos').mkdir()
    (d / 'videos' / 's00_A_vlm_only.mp4').symlink_to(secret)
    names = [str(secret), '../../../../secret.png', str(images / 'link.png'), 'images/..', 5, '/elsewhere/images/ok.png']
    (d / 'vlm' / 's00_A_vlm_only' / 'calls.jsonl').write_text(''.join(json.dumps(dict(t=1, wall_s=1, purpose='x', image=n)) + '\n' for n in names))
    assert [api.get(f'/api/vlm-calls/r:s00_A_vlm_only:{i + 1}/image')[0] for i in range(6)] == [404] * 5 + [200]
    assert api.get('/api/episodes/r:s00_A_vlm_only/video')[0] == 404


def test_byte_ranges():
    assert byte_range('bytes=0-3', 10) == (0, 3) and byte_range('bytes=8-99', 10) == (8, 9) and byte_range('bytes=-2', 10) == (8, 9)
    assert byte_range(None, 10) is None and byte_range('bytes=10-', 10) is False


def test_http(api):
    s = make_server(api, port=0)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    base = f'http://127.0.0.1:{s.server_port}'

    def fetch(path, **headers):
        try:
            r = urllib.request.urlopen(urllib.request.Request(base + path, headers=headers), timeout=10)
            return r.status, r.headers, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.headers, e.read()
    try:
        status, headers, body = fetch('/')
        assert status == 200 and b'<main' in body and "script-src 'self'" in headers['Content-Security-Policy']
        status, headers, body = fetch(f'/api/episodes/{BT}/video', Range='bytes=4-7')
        assert (status, body) == (206, b'ftyp') and headers['Content-Range'].startswith('bytes 4-7/')
        assert fetch(f'/api/episodes/{BT}/video', Range='bytes=99999999-')[0] == 416
        assert fetch('/api/runs', Host='evil.example')[0] == 403
        assert fetch('/api/runs/none')[0] == 404
        with pytest.raises(urllib.error.HTTPError, match='501'):
            urllib.request.urlopen(base + '/api/runs', data=b'x', timeout=10)
    finally:
        s.shutdown()
        s.server_close()


# -- command line and export

def test_cli(fake_runs, capsys):
    def run(*args):
        assert cli.main(['--runs-dir', str(fake_runs), *args]) == 0
        return capsys.readouterr().out
    assert '9/14' in run('runs') and 'FAKE partial' in run('runs')
    assert run('episodes', '--policy', 'vlm_bt').count('FAKE\n') == 5
    assert [e['status'] for e in json.loads(run('episodes', '--status', 'infra', '--json'))] == ['infra']
    assert 'Step by step' in run('show', 's00_A_vlm_bt') and 'PARTIAL' in run('show', RUN)
    assert '> ' in run('show', f'{BT}:2') and json.loads(run('show', f'{BT}:2', '--json'))['purpose'] == 'plan'
    assert len(json.loads(run('failures', '--json', '--failure-code', 'missed_grasp'))) == 1
    assert 'missed_grasp' in run('failures')
    assert len(json.loads(run('vlm-calls', BT, '--json'))) == 5 and 'ERROR' in run('vlm-calls', ONLY, '--errors')
    assert all(json.loads(x)['type'] for x in run('tail', '--once', '--json').splitlines())
    assert '\x1b' not in run('show', ONLY)
    assert cli.main(['--runs-dir', str(fake_runs), 'show', 'nope']) == 1
    assert 'no episode' in capsys.readouterr().err


def test_export_is_one_safe_file(fake_runs, tmp_path):
    out = tmp_path / 'run.html'
    assert web.main(['export', '--run-dir', str(fake_runs / RUN), '--out', str(out), '--max-mb', '6']) == 0
    html = out.read_text()
    assert out.stat().st_size < 6e6
    data = re.search(r'<script type="application/json" id="export-data">(.*?)</script>', html, re.S)
    store_js, markup = json.loads(data[1]), html.replace(data[0], '')
    assert '<' not in data[1] and 'alert(1)' in data[1]  # hostile text is there, but cannot open or close a tag
    assert not re.findall(r'''<(?:script|link|img)[^>]*(?:src|href)=["'](?!data:)|url\(\s*["']?(?!data:)|@import|https?://(?!www\.w3\.org/2000/svg)''', markup)
    assert len(store_js['data']['/api/episodes']['items']) == 11 and len(store_js['media']) > 100
    assert any(v['src'].startswith('data:video/mp4') for v in store_js['media'].values())


def test_export_respects_a_tight_limit(fake_runs, tmp_path):
    out = tmp_path / 'small.html'
    assert web.main(['export', '--run-dir', str(fake_runs / RUN), '--out', str(out), '--max-mb', '1.6', '--no-video']) == 0
    assert out.stat().st_size <= 1.6e6 and 'VLM images (size limit)' in out.read_text()
    assert web.main(['export', '--run-dir', str(tmp_path / 'none'), '--out', str(out)]) == 2


def test_numbers_are_json_safe():
    assert store.clean(dict(a=[math.inf, math.nan, 1])) == dict(a=[None, None, 1])
