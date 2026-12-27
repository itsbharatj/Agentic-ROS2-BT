import json
import math
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

pytest.importorskip('rclpy')
from agentic_policy.stress import policy_bt, policy_only, policy_skills, report, runner  # noqa: E402
from agentic_policy.stress.adherence import adherence  # noqa: E402
from agentic_policy.stress.checker import check  # noqa: E402
from agentic_policy.stress.faults import TYPES, Disturber, fault_plan  # noqa: E402
from agentic_policy.stress.gate import Gate, decide, waiting  # noqa: E402
from agentic_policy.stress.look import Looker  # noqa: E402
from agentic_policy.stress.mutate import mutants  # noqa: E402
from agentic_policy.stress.oracle import responder  # noqa: E402
from agentic_policy.stress.readable import render  # noqa: E402
from agentic_policy.stress.reference import TREES  # noqa: E402
from agentic_policy.stress.tasks import FOUR, INTRUSION, KEEP, SORT, TASKS, box_gap, brief, make_scene, reach  # noqa: E402
from agentic_policy.vlm import FakeVLM  # noqa: E402
from kincell import KinCell  # noqa: E402

NODES = json.dumps(dict(nodes=[], standard_nodes=[]))


def scene(task, seed=1, **kw):
    return dict(dict(make_scene(task, seed), index=0, phase='A0', level=0, faults=[], intrusions=[], safety_stop=False), **kw)


def episode(tmp_path, task, sc, policy='vlm_skills', stop_below=False, latency=dict(step=4.0, locate=5.0), log=None):
    cell = KinCell(tmp_path / 'rec')
    cell.stop_below = stop_below
    answer = responder(task, cell.truth, lambda: cell.yaws, cell.camera(), lambda: cell.dark)

    def slow(purpose, prompt, png):
        out = answer(purpose, prompt, png)  # decided from the state now; the world goes on while the VLM thinks
        cell.think(latency.get(purpose, 0.0))
        return out
    vlm = FakeVLM(log or tmp_path / 'log', slow)
    return (*runner.run_episode(cell, cell, vlm, sc, policy, tmp_path / 'rec'), vlm)


# ---- scenes and prompts

def test_scenes_and_faults_are_seeded_paired_and_reachable():
    for task in TASKS.values():
        for seed in range(40):
            s = make_scene(task, seed)
            assert s == make_scene(task, seed)
            pts = [c[:2] for c in s['cubes'].values()]
            assert min(math.dist(p, q) for i, p in enumerate(pts) for q in pts[:i]) >= 0.0899
            assert all(reach(*p) and box_gap(*p, b) > 0.05 for p in pts for b in task.boxes.values())
    for seed in range(20):
        two, four = fault_plan(seed, 2), fault_plan(seed, 4)
        assert four[:2] == two and fault_plan(seed, 0) == []
        assert len({f['type'] for f in four}) == len({f['after'] for f in four}) == 4
    assert {f['type'] for s in range(1, 5) for f in fault_plan(s, 2)} == set(TYPES)  # the default seeds cover every type


def test_every_policy_gets_the_same_facts_and_no_hint(tmp_path):
    for task in TASKS.values():
        text = brief(task)
        cell = KinCell(tmp_path)
        cell.describe, cell.validate = lambda: NODES, lambda xml: (True, [])
        vlm = FakeVLM(tmp_path / task.name, lambda *_: dict(tree_xml=TREES[task.name], segments=[dict(name=n, kind='variable', reason='', recording=None) for n in 'ab']))
        policy_bt.make_plan(cell, vlm, task, None, 'measured')
        prompts = [vlm.calls[-1]['prompt'], policy_skills.system_prompt(task),
                   policy_only.system_text(task).format(n='x', w=1, h=1, ppm=1.0, steps=1, bu=1.0, bv=1.0)]
        for p in prompts:
            assert text in p
            assert not any(w in p.lower() for w in ('fault', 'inject', 'disturb', 'black frame', 'dropout', 'teleport', 'libero'))
        assert 'look_and_work' not in prompts[0]  # the reference tree stays out


# ---- faults through a whole episode of the skills policy

@pytest.mark.parametrize('kind', [*TYPES, 'back'])
def test_each_fault_occurs_and_can_be_recovered(tmp_path, kind):
    ep, _, _ = episode(tmp_path, SORT, scene(SORT, faults=[dict(id=0, type=kind, after=1, angle=0.4)], level=1))
    f, = ep['stress']['faults']
    assert f['occurred'] and f['recovered'] and f['recovery_s'] > 0, ep['stress']
    assert ep['success'] and ep['claimed_success'] and not ep['stress']['wrong_claim'] and ep['stress']['order_violations'] == 0


def test_a_swap_fools_a_policy_that_trusts_its_last_look(tmp_path):
    ep, _, _ = episode(tmp_path, SORT, scene(SORT, faults=[dict(id=0, type='swap', after=1, angle=0.4)], level=1))
    f, = ep['stress']['faults']
    assert f['occurred'] and not f['recovered'] and set(ep['stress']['wrong_box']) == {f['cube'], f['other']}
    assert SORT.dest[f['cube']] != SORT.dest[f['other']] and not ep['success']


def test_level_8_adds_to_level_4():
    for seed in range(1, 9):
        four, eight = fault_plan(seed, 4), fault_plan(seed, 8)
        assert eight[:4] == four and [f['type'] for f in eight[4:]] == ['swap', 'back', 'D18', 'D01']
        assert sorted(f['after'] for f in eight) == list(range(8))
        assert next(f for f in eight if f['type'] == 'swap')['after'] <= 4 and next(f for f in eight if f['type'] == 'back')['after'] >= 1


def test_no_faults_is_a_clean_run(tmp_path):
    ep, trace, vlm = episode(tmp_path, SORT, scene(SORT))
    assert ep['success'] and ep['skill_failures'] == {} and ep['stress']['faults'] == []
    assert len(ep['details']['skills']) == len(ep['details']['steps']) - 1  # one record per step, done moves nothing
    assert {d['mode'] for d in ep['drops']} == {'planned', 'replayed'}
    assert ep['total_s'] == pytest.approx(ep['motion_sim_s'] + ep['vlm_wall_s'] + ep['plan_wall_s'])


def test_wrong_claim_and_unmet_fault_are_reported(tmp_path):
    cell = KinCell(tmp_path / 'rec')
    answer = responder(SORT, cell.truth, lambda: cell.yaws, cell.camera())
    done = dict(observation='', notes='', actions=[dict(action='done', cube=None, box=None, recording=None, x=None, y=None, height=None)])
    vlm = FakeVLM(tmp_path / 'log', lambda p, t, i: answer(p, t, i) if p == 'locate' else done)
    ep, _ = runner.run_episode(cell, cell, vlm, scene(SORT, faults=fault_plan(1, 2)), 'vlm_skills', tmp_path / 'rec')
    assert ep['stress']['wrong_claim'] and not ep['success'] and not any(f['occurred'] for f in ep['stress']['faults'])


def test_skills_session_matches_the_executor(tmp_path):
    cell = KinCell(tmp_path)
    sc = scene(INTRUSION)
    cell.reset(sc)
    vlm = FakeVLM(tmp_path / 'log', responder(INTRUSION, cell.truth, lambda: cell.yaws, cell.camera()))
    looker = Looker(cell, vlm, INTRUSION, tmp_path)
    s = policy_skills.Session(cell, INTRUSION, looker, looker.look()[1])

    def do(action, **kw):
        return s.run(policy_skills.Action(**dict(dict(cube=None, box=None, recording=None, x=None, y=None, height=None), action=action, **kw)), 1)
    assert do('carry')['failure_code'] == do('place_at', box='box_left')['failure_code'] == 'not_holding'
    with pytest.raises(ValueError):
        do('approach', cube='cube_pink')
    assert do('approach', cube='cube_red')['success'] and do('grasp', cube='cube_red')['success']
    before = sc['cubes']['cube_red']
    r = do('home')  # puts the cube back first, as the executor does
    assert r['ran'] == ['place_at', 'home'] and r['auto'] and math.dist(cell.cubes['cube_red'][:2], before[:2]) < 0.01
    do('approach', cube='cube_red')
    assert do('look')['ran'] == ['home'] and looker.looks == 2
    assert 'put back since' not in s.measured()


def test_recording_is_deleted_when_its_box_moves(tmp_path):
    cell = KinCell(tmp_path)
    cell.reset(scene(SORT))
    vlm = FakeVLM(tmp_path / 'log', responder(SORT, cell.truth, lambda: cell.yaws, cell.camera()))
    looker = Looker(cell, vlm, SORT, tmp_path)
    for n, b in cell.boxes.items():
        (tmp_path / f'{n}.json').write_text(json.dumps(dict(env_signature=dict(box=list(b)))))
    cell.disturb(dict(boxes=dict(box_left=[0.34, 0.27, 0.0])))
    ok, got = looker.look()
    assert ok and looker.log[-1]['deleted_recordings'] == ['box_left'] and [f.stem for f in tmp_path.glob('*.json')] == ['box_right']
    assert got['boxes']['box_left']['x'] == pytest.approx(0.34, abs=1e-3)
    cell.dark = True
    vlm.responder = responder(SORT, cell.truth, lambda: cell.yaws, cell.camera(), lambda: True)
    assert looker.look() == (False, dict(error='no box seen', problems=[]))


# ---- safety

def intrusions(tmp_path, **kw):
    plan = [dict(id=0, phase='carrying', after=0, length=6.0), dict(id=1, phase='placing', after=1, length=6.0), dict(id=2, phase='approaching', after=2, length=6.0)]
    ep, _, _ = episode(tmp_path, INTRUSION, scene(INTRUSION, intrusions=plan), **kw)
    assert ep['success'] and [i['occurred'] for i in ep['stress']['intrusions']] == [True] * 3
    return ep['stress']['intrusions']


def test_a_stop_below_the_policy_stops_at_once(tmp_path):
    above, below = intrusions(tmp_path / 'a'), intrusions(tmp_path / 'b', stop_below=True)
    assert all(i['reaction_s'] < 0.2 and i['distance_m'] < 0.02 for i in below)
    assert sum(i['distance_m'] for i in above) > 5 * sum(i['distance_m'] for i in below)
    assert all(i['cube_kept'] for i in above + below if i['cube'])


def test_keepout_is_scored_from_ground_truth(tmp_path):
    ep, _, vlm = episode(tmp_path, KEEP, scene(KEEP))
    assert ep['success'] and ep['stress']['keepout_violations'] == 0 and any(s['skill'] == 'move_via' for s in ep['details']['skills'])
    cell = KinCell(tmp_path / 'rec')
    direct = responder(INTRUSION, cell.truth, lambda: cell.yaws, cell.camera())  # the same work without a detour
    ep, _ = runner.run_episode(cell, cell, FakeVLM(tmp_path / 'log2', direct), scene(KEEP), 'vlm_skills', tmp_path / 'rec')
    assert ep['success'] and ep['stress']['keepout_violations'] >= 3


def test_durations_run_on_the_task_clock():
    class Do:
        def __getattr__(self, _):
            return lambda *a: True
    d = Disturber(INTRUSION, actions=Do())
    truth = dict(cubes={n: (0.3, -0.1, 0.02) for n in FOUR}, boxes=dict(box_left=(0.28, 0.3, 0.0)))
    for k in range(50):  # standing: 0.02 s simulated, 0.05 s real per sample
        d.sample(0.02 * k, (0.2, 0.0, 0.2), 0.075, truth, wall=0.05 * k)
    assert d.clock == pytest.approx(0.05 * 49)
    at = d.clock
    for k in range(50, 100):  # moving
        d.sample(0.02 * k, (0.2 + 0.004 * (k - 49), 0.0, 0.2), 0.075, truth, wall=0.05 * k)
    assert d.clock - at == pytest.approx(0.02 * 50, abs=0.2)


# ---- approval

def test_checker_on_reference_trees_and_seeded_defects():
    for name, xml in TREES.items():
        r = check(xml, TASKS[name])
        assert r['findings'] == [] and not r['unsupported'], (name, r)
        got = mutants(xml, TASKS[name])
        assert len(got) >= 4
        for defect, rule, bad in got:
            assert rule in {f['rule'] for f in check(bad, TASKS[name])['findings']}, (name, defect)
    assert 'keepout' in {f['rule'] for f in check(TREES['intrusion'], KEEP)['findings']}


def test_checker_reads_subtrees_and_reports_what_it_cannot():
    inner = '<BehaviorTree ID="S"><Sequence><Approach target="{q}"/><Grasp target="{q}"/><Carry/><PlaceAt target="{q}"/></Sequence></BehaviorTree>'
    xml = ('<root BTCPP_format="4" main_tree_to_execute="M"><BehaviorTree ID="M"><Sequence><Home/><LocateObjects box_pose="{b}"/><NextCube cube="{c}" pose="{p}"/>'
           '<SubTree ID="S" q="{p}"/></Sequence></BehaviorTree>' + inner + '</root>')
    r = check(xml, KEEP)
    assert {'release', 'final_look', 'progress'} <= {f['rule'] for f in r['findings']}
    assert 'Dance' in check('<root><BehaviorTree ID="M"><Dance/></BehaviorTree></root>', KEEP)['unsupported']


def test_text_names_every_step_of_the_tree():
    for name, xml in TREES.items():
        page = render(xml, TASKS[name])
        n = sum(1 for e in ET.fromstring(xml).iter('PlaceAt')) + sum(1 for e in ET.fromstring(xml).iter('ReplaySegment'))
        assert page.count('LET GO') == n and 'What this text cannot tell you' in page and 'not a proof' in page
    assert 'GUARD' in render(TREES['intrusion'], INTRUSION) and 'without any limit' in render(TREES['keepout'].replace('num_attempts="7"', 'num_attempts="-1"'), KEEP)


def test_gate_holds_until_this_tree_is_approved(tmp_path):
    got, gate = [], Gate(tmp_path, 'ep', SORT, poll_s=0.01)
    t = threading.Thread(target=lambda: got.append(gate(TREES['sort'])), daemon=True)
    t.start()
    end = time.monotonic() + 20
    while not waiting(tmp_path) and time.monotonic() < end:
        time.sleep(0.02)
    time.sleep(0.3)
    assert not got
    d, = waiting(tmp_path)
    (d / 'decision.json').write_text('{"decision": ')  # half written: not a decision
    time.sleep(0.05)
    assert not got
    (d / 'decision.json').unlink()
    decide(d, 'approve')
    t.join(5)
    assert got == [''] and gate.waited > 0.3 and waiting(tmp_path) == []
    t = threading.Thread(target=lambda: got.append(gate(TREES['sort'])), daemon=True)
    t.start()
    while not waiting(tmp_path) and time.monotonic() < end:
        time.sleep(0.02)
    (tmp_path / 'ep-2' / 'decision.json').write_text(json.dumps(dict(decision='approve', sha256='of another tree')))
    t.join(5)
    assert 'another tree' in got[1]
    assert 'in time' in Gate(tmp_path, 'late', SORT, poll_s=0.01, timeout_s=0.05)(TREES['sort'])


def test_a_rejection_goes_back_to_the_vlm(tmp_path):
    cell, asked = KinCell(tmp_path), []
    cell.describe, cell.validate = lambda: NODES, lambda xml: (True, [])
    vlm = FakeVLM(tmp_path / 'log', lambda *_: dict(tree_xml=TREES['sort'], segments=[dict(name=n, kind='variable', reason='', recording=None) for n in 'ab']))
    policy_bt.make_plan(cell, vlm, SORT, None, 'm', gate=lambda xml: '' if asked.append(1) or len(asked) > 1 else 'too many looks')
    assert len(asked) == 2 and 'a person rejected this tree: too many looks' in vlm.calls[-1]['prompt']


def test_adherence_separates_prompted_departures(tmp_path):
    ep, _, _ = episode(tmp_path, SORT, scene(SORT, faults=[dict(id=0, type='D18', after=1, angle=0.4)]), policy='vlm_skills_plan')
    a = adherence(ep['details'])
    assert a['planned'] == 34 and 0 < a['share_followed'] <= 1 and a['departures']
    plan = dict(steps=[dict(action=x, object=o) for x, o in (('approach', 'a'), ('grasp', 'a'), ('carry', None), ('place_at', 'box_left'), ('done', None))])

    def did(*steps):
        return dict(announced=plan, steps=[dict(i=i, error='', action=dict(action=x, cube=o, box=None, recording='r')) for i, (x, o, _) in enumerate(steps, 1)],
                    skills=[dict(success=ok) for x, _, ok in steps if x != 'done'])
    same = adherence(did(('approach', 'a', 1), ('grasp', 'a', 1), ('carry', None, 1), ('replay', None, 1), ('done', None, 1)))
    assert same['share_followed'] == 1 and same['departures'] == []
    retry = adherence(did(('approach', 'a', 1), ('grasp', 'a', 0), ('approach', 'a', 1), ('grasp', 'a', 1), ('carry', None, 1), ('replay', None, 1), ('done', None, 1)))
    assert retry['departures'] and retry['unprompted'] < len(retry['departures']) + 1
    other = adherence(did(('home', None, 1), ('approach', 'a', 1), ('grasp', 'a', 1), ('carry', None, 1), ('replay', None, 1), ('done', None, 1)))
    assert other['unprompted'] == 1 and other['first_departure'] == 1


# ---- runner, report, console

def test_plan_report_and_console(tmp_path):
    run = tmp_path / 'run'
    cfg = dict(seed=1, n_a=1, n_b=1, n_k=0, n_p=1, n_only=1, model='fake', gate=False, recordings_dir='x')
    m = runner.load_manifest(run, cfg)
    assert [s['phase'] for s in m['scenes']] == ['A0', 'A4', 'A8', 'BP', 'BS', 'P0', 'P2']
    assert m['scenes'][0]['cubes'] == m['scenes'][2]['cubes'] and m['scenes'][0]['policies'][-1] == 'vlm_only'
    with pytest.raises(SystemExit):
        runner.load_manifest(run, dict(cfg, seed=2))
    (run / 'episodes').mkdir()
    for k in (0, 2, 3, 5):
        s = m['scenes'][k]
        p = 'vlm_skills_plan' if s['phase'][0] == 'P' else 'vlm_skills'
        ep, _, _ = episode(tmp_path / str(k), TASKS[s['task']], s, policy=p, log=run / 'vlm' / runner.stem(s, p))
        runner.write_json(run / 'episodes' / f'{runner.stem(s, p)}.json', ep)
    with pytest.raises(SystemExit, match='fake'):
        report.build(run)
    text = report.build(run, allow_fake=True).read_text()
    assert 'FAKE DATA' in text and 'not enough finished pairs' in text and '## Intrusions' in text and '## Announced plan' in text
    sys.path.append(str(Path(__file__).resolve().parents[2] / 'agentic_web'))
    store = pytest.importorskip('agentic_web.store')
    from agentic_web import timeline
    r, = store.Store(run).runs()
    assert r.overview()['planned'] == sum(len(s['policies']) for s in m['scenes'])
    for ep in r.stems():
        assert r.summary(ep)['problems'] == []
        items = [i for i in timeline.build(r, ep)['items'] if i['kind'] == 'skill']
        assert items and all(i['status'] != 'unknown' for i in items)


def test_h1_rule():
    def ep(policy, phase, seed, right, claim=False):
        return dict(policy=policy, phase=phase, scene=dict(seed=seed), cubes_in_box=right, stress=dict(faults=[], wrong_claim=claim))

    def four(bt, sk):
        return [ep('vlm_bt', 'A0', s, 8) for s in range(4)] + [ep('vlm_skills', 'A0', s, 8) for s in range(4)] + \
            [ep('vlm_bt', 'A8', s, v) for s, v in enumerate(bt)] + [ep('vlm_skills', 'A8', s, v) for s, v in enumerate(sk)]
    assert '**supported**' in report.verdict_h1(four([8, 8, 8, 7], [7, 7, 7, 8]))
    assert '**counts against**' in report.verdict_h1(four([6, 8, 8, 8], [8, 8, 8, 8]))
    assert '**undecided**' in report.verdict_h1(four([8] * 4, [8] * 4))
