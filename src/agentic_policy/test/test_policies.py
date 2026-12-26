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
