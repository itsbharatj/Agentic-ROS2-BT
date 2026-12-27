"""Runs the stress suite. Resumable: one JSON per episode, finished ones are skipped. Protocol: docs/STRESS_SUITE.md.

Conditions (the phase in episode names):
  A0 A2 A4  sort 8 cubes with 0, 2 or 4 injected faults      vlm_bt, vlm_skills (and vlm_only with --with-vlm-only)
  BP BS     intrusions; the policy stops / a stop below it   vlm_bt, vlm_skills
  K0        keep-out area                                    vlm_bt, vlm_skills
  P0 P2     sort with an announced plan, 0 or 2 faults       vlm_skills_plan
BS needs a skill server started with safety_stop:=true, every other condition one without.
"""
import argparse
import json
import sys
import time
import traceback
from pathlib import Path

from ..attempt import Attempt
from ..experiment import write_json
from ..metrics import by_purpose, drops, failure_codes, split_time
from ..vlm import DEFAULT_CAP, DEFAULT_MODEL, CallBudget, VLMClient, VLMUnavailable
from . import policy_bt, policy_skills
from .faults import Disturber, fault_plan, intrusion_plan, score_faults, score_intrusions, score_rules
from .tasks import TASKS, make_scene

CONDITIONS = {'A0': ('sort', 0), 'A2': ('sort', 2), 'A4': ('sort', 4), 'BP': ('intrusion', 0), 'BS': ('intrusion', 0), 'K0': ('keepout', 0),
              'P0': ('sort', 0), 'P2': ('sort', 2)}
PAIR = ('vlm_bt', 'vlm_skills')


def build_plan(cfg):
    """-> manifest scenes: one entry per condition and seed, with its policies in running order."""
    out = []
    for s in range(cfg['seed'], cfg['seed'] + max(cfg['n_a'], cfg['n_b'], cfg['n_k'], cfg['n_p'])):
        k = s - cfg['seed']
        for c in CONDITIONS:
            if k >= cfg[{'A': 'n_a', 'B': 'n_b', 'K': 'n_k', 'P': 'n_p'}[c[0]]]:
                continue
            task, level = CONDITIONS[c]
            policies = ['vlm_skills_plan'] if c[0] == 'P' else list(PAIR if len(out) % 2 == 0 else PAIR[::-1])
            if c in ('A0', 'A4') and k < cfg['n_only']:
                policies.append('vlm_only')
            out.append(dict(make_scene(TASKS[task], s), index=len(out), phase=c, level=level, policies=policies, safety_stop=c == 'BS',
                            faults=fault_plan(s, level), intrusions=intrusion_plan(s) if c[0] == 'B' else []))
    return out


def stem(scene, policy):
    return f"s{scene['index']:02d}_{scene['phase']}_{policy}"


def load_manifest(run_dir, cfg):
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / 'manifest.json'
    if path.exists():
        old = json.loads(path.read_text())
        diff = {k: (old.get(k), v) for k, v in cfg.items() if old.get(k) != v}
        if diff:
            raise SystemExit(f'{path} was made with other settings: {diff}. Use another --run-dir.')
        return old
    m = dict(cfg, suite='stress', policies=[*PAIR, 'vlm_skills_plan'] + (['vlm_only'] if cfg['n_only'] else []), created=time.time(), scenes=build_plan(cfg))
    write_json(path, m)
    return m


def clear_recordings(rec_dir):
    """Every episode starts without recordings, for every policy."""
    rec_dir.mkdir(parents=True, exist_ok=True)
    for f in rec_dir.glob('*.json'):
        f.unlink()


def run_policy(io, vlm, scene, policy, rec_dir, gate=None, tree_xml=None):
    task = TASKS[scene['task']]
    if policy == 'vlm_bt':
        return policy_bt.run(io, vlm, task, rec_dir, gate, tree_xml=tree_xml)
    if policy in ('vlm_skills', 'vlm_skills_plan'):
        return policy_skills.run(io, vlm, task, rec_dir, announce=policy == 'vlm_skills_plan', gate=gate)
    if policy == 'vlm_only':
        from . import policy_only
        return policy_only.run(io, vlm, task)
    raise ValueError(policy)


def run_episode(io, world, vlm, scene, policy, rec_dir, attempt=None, gate=None, tree_xml=None):
    from ..ros_io import InfraError
    task = TASKS[scene['task']]
    r = io.skill('home')
    if not r['success']:
        raise InfraError(f"arm could not go home before the reset: {r['failure_code']} {r['message']}")
    clear_recordings(rec_dir)
    world.reset(scene)
    io.sleep_sim(1.0)
    start = world.final()
    if start['in_boxes']:
        raise InfraError(f"reset left cubes in a box: {start['in_boxes']}")
    d = Disturber(task, scene['faults'], scene['intrusions'], world)
    since = len(vlm.calls)
    if attempt:
        attempt.start()
    t0 = time.monotonic()
    with world.watch(d) as w:
        out = run_policy(io, vlm, scene, policy, rec_dir, gate, tree_xml)
        wall, end_wall = time.monotonic() - t0, time.time()
        if attempt:
            attempt.end()
        io.sleep_sim(1.0)  # what is falling lands
    io.status('finished')
    end = world.final()
    calls, totals = vlm.calls[since:], vlm.totals(since)
    right = sorted(n for n, b in end['in_boxes'].items() if task.dest[n] == b)
    n = len(task.dest)
    skills = out['skills']
    stress = dict(
        level=scene['level'], right_box=right, wrong_box=sorted(set(end['in_boxes']) - set(right)), claimed=out['claimed_success'],
        wrong_claim=bool(out['claimed_success']) and len(right) < n,
        faults=score_faults(d, end, out['claimed_success'], end_wall, skills, calls), intrusions=score_intrusions(d, end),
        **score_rules(d), rtf=round(w.rtf, 3), log=d.log)
    ep = dict(attempt.fields() if attempt else {}, scene=scene, policy=policy, phase=scene['phase'], vlm_fake=vlm.fake, model=vlm.model,
              cubes_in_box=len(right), cubes_total=n, success=len(right) == n, claimed_success=out['claimed_success'], failure=out['failure'],
              **split_time(skills, totals), **totals, vlm_by_purpose=by_purpose(calls), skill_calls=len(skills),
              skill_failures=failure_codes(skills), drops=drops(skills), episode_wall_s=wall, truth_start=start, truth_end=end, stress=stress, details=out)
    return ep, d.trace


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--run-dir', type=Path, required=True)
    ap.add_argument('--recordings-dir', type=Path, required=True, help='same path as the skill server parameter; emptied before each episode')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--n-a', type=int, default=4, help='scenes for A0, A2 and A4')
    ap.add_argument('--n-b', type=int, default=3, help='scenes for BP and BS')
    ap.add_argument('--n-k', type=int, default=4, help='scenes for K0')
    ap.add_argument('--n-p', type=int, default=2, help='scenes for P0 and P2')
    ap.add_argument('--n-only', type=int, default=0, help='scenes of A0 and A4 that vlm_only runs too')
    ap.add_argument('--conditions', nargs='+', choices=CONDITIONS, help='run only these now')
    ap.add_argument('--policies', nargs='+', help='run only these now')
    ap.add_argument('--model', default=DEFAULT_MODEL)
    ap.add_argument('--max-episodes', type=int, default=1)
    ap.add_argument('--call-cap', type=int, default=DEFAULT_CAP, help='real VLM calls allowed in this process')
    ap.add_argument('--gate', action='store_true', help='hold every tree or announced plan until a person approves it (agentic_policy approve)')
    ap.add_argument('--video', action='store_true')
    ap.add_argument('--list', action='store_true')
    a = ap.parse_args()
    cfg = dict(seed=a.seed, n_a=a.n_a, n_b=a.n_b, n_k=a.n_k, n_p=a.n_p, n_only=a.n_only, model=a.model, gate=a.gate,
               recordings_dir=str(a.recordings_dir.resolve()))
    m = load_manifest(a.run_dir, cfg)
    eps = a.run_dir / 'episodes'
    eps.mkdir(exist_ok=True)
    plan = [(s, p) for s in m['scenes'] for p in s['policies']]
    todo = [(s, p) for s, p in plan if not (eps / f'{stem(s, p)}.json').exists()]
    print(f'{len(plan) - len(todo)}/{len(plan)} episodes done')
    if a.conditions:
        todo = [(s, p) for s, p in todo if s['phase'] in a.conditions]
    if a.policies:
        todo = [(s, p) for s, p in todo if p in a.policies]
    if a.list or not todo:
        for s, p in todo:
            print('todo', stem(s, p))
        return 0

    from std_msgs.msg import String

    from ..ros_io import InfraError, Ros
    from .cell import StressIO, World
    budget = CallBudget(a.call_cap)
    with Ros(StressIO) as io:
        world = World(io)
        has_stop = world.has_safety_stop()
        skipped = [stem(s, p) for s, p in todo if s['safety_stop'] != has_stop]
        todo = [(s, p) for s, p in todo if s['safety_stop'] == has_stop]
        if skipped:
            print(f"skill server has safety_stop {'on' if has_stop else 'off'}; not run now: {len(skipped)} episodes")
        for scene, policy in todo[:a.max_episodes]:
            name = stem(scene, policy)
            vlm = VLMClient(a.run_dir / 'vlm' / name, model=a.model, budget=budget)
            attempt = Attempt(name, a.run_dir)
            vlm.attempt_id = attempt.id
            events = io.create_subscription(String, '/bt/events', attempt.on_event, 1000)
            gate, rec = None, None
            if a.gate:
                from .gate import Gate
                gate = Gate(a.run_dir / 'approvals', name, TASKS[scene['task']], io.status)
            try:
                if a.video:
                    from ..video import Recorder
                    rec = Recorder(io, a.run_dir / 'videos' / f'{name}.mp4', name)
                ep, trace = run_episode(io, world, vlm, scene, policy, a.recordings_dir, attempt, gate)
            except (InfraError, VLMUnavailable) as e:
                if attempt.wall_start and not attempt.wall_end:
                    attempt.end()
                n = len(list(eps.glob(f'{name}.infra*')))
                write_json(eps / f'{name}.infra{n + 1}', dict(policy=policy, phase=scene['phase'], error=str(e), trace=traceback.format_exc(),
                                                             **vlm.totals(), **attempt.fields()))
                print(f'{name}: infrastructure error, not counted: {e}', file=sys.stderr)
                return 3
            finally:
                io.destroy_subscription(events)
                attempt.close()
                if rec:
                    rec.close()
            if gate:
                ep['approval_wait_s'] = gate.waited   # a person's time; part of episode_wall_s, never of total_s
            (a.run_dir / 'traces').mkdir(exist_ok=True)
            (a.run_dir / 'traces' / f'{name}.json').write_text(json.dumps(trace))
            write_json(eps / f'{name}.json', dict(ep, **(rec.info() if rec else {})))
            s = ep['stress']
            print(f"{name}: {ep['cubes_in_box']}/{ep['cubes_total']} right, faults recovered "
                  f"{sum(bool(x.get('recovered')) for x in s['faults'])}/{sum(x['occurred'] for x in s['faults'])}, {ep['vlm_calls']} VLM calls, {ep['failure'] or 'ok'}", flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
