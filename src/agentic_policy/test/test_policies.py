import json

import pytest
from agentic_policy import experiment as X
from agentic_policy import policy_vlm_bt, policy_vlm_only, report
from agentic_policy.library import Library
from agentic_policy.metrics import drops, skills_from_events, split_time
from agentic_policy.planner import Plan, lint
from agentic_policy.scenes import build_scenes
from agentic_policy.vlm import FakeVLM, VLMUnavailable
from fakes import TREE, FakeIO, perfect_vlm, plan


def setup(tmp_path, trees=None, **kw):
    sc = build_scenes(1)
    io = FakeIO(sc[0], tmp_path / 'rec', **kw)
    return sc, io, FakeVLM(tmp_path / 'log', perfect_vlm(io, trees)), Library(tmp_path / 'lib', tmp_path / 'rec')


def test_bt_plans_once_then_reuses_until_box_moves(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    eps = [X.run_episode(io, io, vlm, s, 'vlm_bt', lib) for s in scenes]
    assert all(e['success'] and e['claimed_success'] for e in eps)
    assert [e['details']['new_environment'] for e in eps] == [p in 'AC' for p in 'ABBBCDD']
    assert [e['vlm_calls'] for e in eps] == [3, 2, 2, 2, 3, 2, 2]  # the first look is reused by the tree
    ok = [[d['mode'] for d in e['drops'] if d['success']] for e in eps]
    assert ok[0] == ['planned'] + ['replayed'] * 3 and ok[1] == ['replayed'] * 4 and ok[4][0] == 'planned'


def test_invalid_trees_feed_errors_back_then_fail(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    io.validate = lambda xml: (False, ['unknown node Foo'])
    ep = X.run_episode(io, io, vlm, scenes[0], 'vlm_bt', lib)
    assert ep['failure'].startswith('planning_failed') and ep['cubes_in_box'] == 0 and not lib.data['envs']
    assert not any('SECRET' in c['prompt'] for c in vlm.calls)  # the executor's example tree is withheld
    prompts = [c['prompt'] for c in vlm.calls if c['purpose'] == 'plan']
    assert len(prompts) == 3 and 'unknown node Foo' in prompts[1] and 'unknown node' not in prompts[0]


def test_lint():
    assert lint(Plan(**plan())) == []
    assert any('record_as' in e for e in lint(Plan(**plan(TREE.replace('record_as="drop"', '')))))
    assert 'parse' in lint(Plan(**plan('<root>')))[0]


def test_box_moved_mid_run_drops_recording(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    X.run_episode(io, io, vlm, scenes[0], 'vlm_bt', lib)
    first = lib.active
    svc = policy_vlm_bt.LocateService(io, vlm, lib, 8)
    io.scene['box'][0] += 0.05
    ok, o = svc.handle()
    assert ok and lib.active != first and lib.recordings() == {} and svc.log[-1]['invalidated'].startswith('box moved')


def test_vlm_outage_is_not_a_result(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    real, n = vlm.responder, []

    def flaky(*a):
        n.append(1)
        if len(n) == 3:  # the tree's second look
            return dict(_raw=True, is_error=True, subtype='success', result='limit')
        return real(*a)
    vlm.responder = flaky
    with pytest.raises(VLMUnavailable):
        X.run_episode(io, io, vlm, scenes[0], 'vlm_bt', lib)


def test_vlm_only_clears_the_table(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    ep = X.run_episode(io, io, vlm, scenes[0], 'vlm_only', lib)
    assert ep['success'] and ep['claimed_success'] and ep['vlm_calls'] == 33
    assert ep['total_s'] == pytest.approx(ep['motion_sim_s'] + ep['vlm_wall_s'] + ep['plan_wall_s'])
    assert 'set_gripper 0.000 -> ok, gripper 0.040' in vlm.calls[-1]['prompt']


def test_vlm_only_step_limit_and_rejections(tmp_path):
    scenes, io, vlm, _ = setup(tmp_path)
    a = dict(action='move_to', target_pixel=None, pixel_plane='table', height_m=2.0, edge_pixels=None, opening_m=None)
    vlm.responder = lambda *_: dict(observation='', notes='', actions=[a])
    out = policy_vlm_only.run(io, vlm, max_steps=5)
    assert out['failure'] == 'step_limit' and len(out['steps']) == 5 and not out['skills']
    assert 'rejected' in vlm.calls[1]['prompt']


def test_unmeasured_time_stays_unknown():
    ev = [{'node': 'Grasp', 'from': 'RUNNING', 'to': 'SUCCESS'}]
    t = split_time(skills_from_events(ev), dict(vlm_wall_s=1.0))
    assert t['total_s'] is None and t['motion_sim_s'] is None
    refused = [{'node': 'PlaceAt', 'from': 'IDLE', 'to': 'FAILURE', 'failure_code': 'not_holding'}]
    assert split_time(skills_from_events(refused), dict(vlm_wall_s=1.0))['total_s'] == 1.0
    back = [{'node': 'PlaceAt', 'from': 'RUNNING', 'to': 'SUCCESS', 'auto': True, 'sim_duration': 1, 'plan_wall_s': 1}]
    assert drops(skills_from_events(back)) == []


def test_scenes_are_seeded_and_alternated():
    assert build_scenes(3) == build_scenes(3) != build_scenes(4)
    order = [p for _, p in X.schedule(build_scenes(3))]
    assert order[:4] == ['vlm_bt', 'vlm_only', 'vlm_only', 'vlm_bt']


def test_snapshot_undoes_unfinished_episode(tmp_path):
    rec = tmp_path / 'rec'
    s = X.Snapshot(tmp_path, rec)
    s.take(tmp_path / 'ep.json')
    (rec / 'drop.json').write_text('{}')
    X.Snapshot(tmp_path, rec).settle()  # as after a crash
    assert not (rec / 'drop.json').exists()
    s.take(tmp_path / 'ep.json')
    (rec / 'drop.json').write_text('{}')
    (tmp_path / 'ep.json').write_text('{}')
    s.settle()
    assert (rec / 'drop.json').exists()


def test_report(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    run = tmp_path / 'run'
    cfg = dict(seed=1, n_b=3, n_d=2, box_home=[0.30, 0.27, 0], box_moved=[0.36, 0.23, 0], actions_per_call=1, model='m')
    X.load_manifest(run, cfg)
    with pytest.raises(SystemExit):
        X.load_manifest(run, dict(cfg, seed=2))
    (run / 'episodes').mkdir()
    for s, p in X.schedule(scenes)[:6]:
        ep = X.run_episode(io, io, vlm, s, p, lib)
        X.write_json(X.episode_path(run, s, p), ep)
    with pytest.raises(SystemExit, match='test VLM'):
        report.build(run)
    for f in (run / 'episodes').glob('*.json'):
        X.write_json(f, dict(json.loads(f.read_text()), vlm_fake=False))
    text = report.build(run).read_text()
    assert '6 of 14 planned' in text and '| planned | 1 |' in text and '| replayed | 11 |' in text
    assert (run / 'report' / 'time.png').stat().st_size > 5000


def test_main_is_resumable_and_reruns_infra_errors(tmp_path, monkeypatch, capsys):
    ros_io = pytest.importorskip('agentic_policy.ros_io')
    io = FakeIO(build_scenes(1)[0], tmp_path / 'rec')

    class Ctx:
        def __enter__(self): return io
        def __exit__(self, *_): pass
    monkeypatch.setattr(ros_io, 'Ros', Ctx)
    monkeypatch.setattr(ros_io, 'Referee', lambda _: io)
    monkeypatch.setattr(X, 'VLMClient', lambda d, model, budget: FakeVLM(d, perfect_vlm(io)))
    argv = ['x', '--run-dir', str(tmp_path / 'run'), '--recordings-dir', str(tmp_path / 'rec'), '--n-b', '1', '--n-d', '0']
    monkeypatch.setattr('sys.argv', argv)
    real = io.execute

    def broken(*a):
        for e in real(*a)['events'][:3]:  # leaves a recording behind; three events arrive, then the simulator dies
            io.sub[2](type('Msg', (), dict(data=json.dumps(e))))
        raise ros_io.InfraError('sim died')
    io.execute = broken
    assert X.main() == 3 and not list((tmp_path / 'rec').iterdir())
    io.execute = real
    for _ in range(3):
        assert X.main() == 0
    done = sorted(p.name for p in (tmp_path / 'run' / 'episodes').iterdir())
    assert done == ['s00_A_vlm_bt.infra1', 's00_A_vlm_bt.json', 's00_A_vlm_only.json', 's01_B_vlm_only.json']
    first = json.loads((tmp_path / 'run' / 'episodes' / 's00_A_vlm_bt.json').read_text())
    assert first['details']['new_environment'] and first['success']
    run = tmp_path / 'run'
    lost = json.loads((run / 'episodes' / 's00_A_vlm_bt.infra1').read_text())
    assert len((run / lost['bt_events_file']).read_text().splitlines()) == 3 and first['bt_events_file'] is None
    ids = [json.loads(x)['attempt_id'] for x in (run / 'vlm' / 's00_A_vlm_bt' / 'calls.jsonl').read_text().splitlines()]
    assert ids == [lost['attempt_id']] * lost['vlm_calls'] + [first['attempt_id']] * first['vlm_calls'] and len(set(ids)) == 2
    for d in (lost, first):
        assert d['episode_wall_start'] <= d['episode_wall_end']
    assert first['episode_wall_end'] - first['episode_wall_start'] == pytest.approx(first['episode_wall_s'], abs=0.05)


def test_skill_wall_times(tmp_path):
    scenes, io, vlm, lib = setup(tmp_path)
    ep = X.run_episode(io, io, vlm, scenes[0], 'vlm_only', lib)
    times = [t for s in ep['details']['skills'] for t in (s['wall_start'], s['wall_end'])]
    assert len(times) == 2 * ep['skill_calls'] and times == sorted(times)

    def e(node, frm, to, wall, **kw):
        return dict(node=node, name=kw.pop('name', node), to=to, wall=wall, **{'from': frm}, **kw)
    ev = [e('PlaceAt', 'IDLE', 'RUNNING', 1.0, name='auto_put_back', auto=True), e('Approach', 'IDLE', 'RUNNING', 1.01),
          e('PlaceAt', 'RUNNING', 'SUCCESS', 3.0, name='auto_put_back', auto=True, skill='place_at'),
          e('Approach', 'RUNNING', 'SUCCESS', 5.0, skill='approach'), e('Approach', 'SUCCESS', 'IDLE', 5.0),
          e('Carry', 'IDLE', 'FAILURE', 6.0, failure_code='not_holding'),
          e('Home', 'IDLE', 'RUNNING', 7.0), e('Home', 'RUNNING', 'IDLE', 8.0, halted=True)]
    got = [(s['skill'], s['wall_start'], s['wall_end']) for s in skills_from_events(ev)]
    assert got == [('place_at', 1.0, 3.0), ('approach', 3.0, 5.0), ('carry', None, None), ('home', 7.0, 8.0)]


def test_scenes_fit_the_reachable_region():
    import math
    from agentic_policy.geometry import CUBE_NAMES
    for seed in range(300):
        for s in build_scenes(seed):
            pts = [c[:2] for c in s['cubes'].values()]
            assert set(s['cubes']) == set(CUBE_NAMES)
            assert all(0.24 <= x <= 0.39 and -0.24 <= y <= 0.08 for x, y in pts)
            assert min(math.dist(p, q) for i, p in enumerate(pts) for q in pts[:i]) >= 0.0899


def test_prompt_heights_are_reachable():
    """The heights and distances told to vlm_only, checked against the arm's kinematics."""
    import re
    import sys
    from pathlib import Path
    sys.path.append(str(Path(__file__).resolve().parents[2] / 'yam_skills'))
    ik_down = pytest.importorskip('yam_skills.kinematics').ik_down
    told = re.search(r'arm\'s base axis.*?: (.*?)\. Beyond', policy_vlm_only.SYSTEM, re.S)[1]
    pairs = [(float(r), float(z)) for r, z in re.findall(r'(0\.\d+) at (?:height )?(0\.\d+)', told)]
    assert len(pairs) == 4
    for r, z in pairs:
        assert ik_down(r, 0, z, 0) and not ik_down(r + 0.015, 0, z, 0)
    for x, y in [(0.39, -0.24), (0.39, 0.08), (0.24, -0.24), X.BOX_HOME[:2], X.BOX_MOVED[:2], (0.38, 0.24)]:
        assert ik_down(x, y, 0.12, 0.3), (x, y)


def test_video_info():
    pytest.importorskip('rclpy')
    from agentic_policy.video import FPS, Recorder
    node = type('Node', (), dict(create_subscription=lambda *a: a, destroy_subscription=lambda *a: None))()
    assert Recorder(node, 'x.mp4', '').info() == dict(video_first_frame_sim_t=None, video_first_frame_wall=None, video_frames=0, video_fps=FPS)
