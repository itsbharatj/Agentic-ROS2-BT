"""LIBERO-Pro 2.0's runtime disturbances of libero_object: where the files are, and a SCRIPTED CHECK WITH GROUND-TRUTH POSES.

The check answers two questions per disturbance: does it occur with this arm and these skills, and what do the skills then report?
It drives the skills from true poses, looks again (true poses again) after a failure, up to --tries picks. It is not a policy result.
"""
import argparse
import json
import math
import os
import tempfile
from pathlib import Path

DYNAMIC = [f'D{i:02d}' for i in range(1, 21)]
FOLDER = {'B': '00_base', 'S': '01_static', 'D': '02_dynamic'}


def bddl(root, case, task_name):
    path = Path(root) / FOLDER[case[0]] / f'{case}__{task_name}.bddl'
    if not path.exists():
        raise FileNotFoundError(path)
    return str(path)


def rect(truth, name):
    lo, hi = truth['extents'][name]
    return dict(name=name, x=(lo[0] + hi[0]) / 2, y=(lo[1] + hi[1]) / 2, yaw=0.0, top=hi[2], size=[hi[0] - lo[0], hi[1] - lo[1]])


def run_case(sim, arm, load, tries):
    from agentic_policy.basket import RELEASE, choose_grasp, grasp_height
    arm.reset(sim.call('load', **load)[0])
    arm.run('home')
    arm.reset(sim.call('begin')[0])
    start = truth = sim.call('truth')[0]
    log, goal, first = [], truth['target'], None

    def do(name, *a, **kw):
        r = arm.run(name, *a, **kw)
        step = sim.call('truth')[0]['steps']
        log.append(f"{name}@{step} " + ('ok' if r['success'] else f"FAILED {r['failure_code']}: {r['message']}"))
        return r['success']
    for n in range(tries):
        o, b = rect(truth, goal), rect(truth, 'basket')
        others = [rect(truth, k) for k in truth['objects'] if k not in (goal, 'basket') and truth['objects'][k][2] > -1]
        g = choose_grasp(dict(o, z=grasp_height(o['top'])), others, b)
        target = (g['x'], g['y'], g['z'], g['yaw'])
        ok = do('approach', target) and do('grasp', target) and do('carry') and (
            do('replay', recording='drop') or (arm.held() and do('place_at', (b['x'], b['y'], RELEASE, 0.0), record_as='drop')))
        if arm.held():  # as the executor does: put it back before the gripper opens
            do('place_at', (*target[:2], target[2] + 0.005, target[3]))
        do('home')
        truth = sim.call('truth')[0]
        if math.dist(truth['objects']['basket'][:2], (b['x'], b['y'])) > 0.015:  # as the policies' library does
            (Path(arm.dir) / 'drop.json').unlink(missing_ok=True)
        if n == 0:
            first = truth['success']
        if truth['success']:
            break
        log.append('look again')
    from .summary import wrong_in_basket
    t = dict(box=[*truth['objects']['basket'][:2], 0], others={k: v for k, v in truth['objects'].items() if k not in (goal, 'basket')})
    d = truth.get('disturbance') or {}
    return dict(target=goal, success=truth['success'], first_try=first, picks=n + 1, last_ok=bool(ok), steps=truth['steps'],
                first_success=truth['first_success'], wrong=wrong_in_basket(t), trigger=d.get('trigger_step'),
                basket_moved_mm=round(1000 * math.dist(start['objects']['basket'][:2], truth['objects']['basket'][:2])),
                events=[{k: v for k, v in e.items() if k not in ('case_id', 'baseline_value', 'applied_value')} for e in d.get('events', [])], log=log)


def main():
    from .scripted import open_sim
    from .skills import Arm
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cases', nargs='+', default=['BASE', *DYNAMIC])
    ap.add_argument('--tasks', type=int, nargs='+', default=[1, 8])
    ap.add_argument('--init', type=int, default=10)
    ap.add_argument('--tries', type=int, default=3)
    ap.add_argument('--bddl', default=os.environ.get('LIBERO_PRO_BDDL'), help='folder with 00_base and 02_dynamic of libero_object')
    ap.add_argument('--out', help='write one JSON line per run')
    a = ap.parse_args()
    sim = open_sim()
    names = [t['name'] for t in sim.call('list_tasks')[0]['tasks']]
    for case in a.cases:
        for t in a.tasks:
            with tempfile.TemporaryDirectory() as rec:
                arm = Arm(lambda act: sim.call('step', action=act)[0], rec)
                try:
                    r = run_case(sim, arm, dict(task=t, init=a.init, bddl=bddl(a.bddl, case, names[t])), a.tries)
                except Exception as e:  # e.g. a disturbance that finds no valid place
                    r = dict(error=repr(e))
            r = dict(case=case, task=t, init=a.init, **r)
            print(json.dumps(r), flush=True)
            if a.out:
                with open(a.out, 'a') as f:
                    f.write(json.dumps(r) + '\n')
    sim.close()


if __name__ == '__main__':
    main()
