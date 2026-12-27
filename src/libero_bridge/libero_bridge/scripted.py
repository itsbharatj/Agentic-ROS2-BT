"""SCRIPTED CHECK WITH GROUND-TRUTH POSES. Tests the skills and the general grasp rule, not a policy: object boxes come from the
simulator, no VLM is involved, and the results must never be reported as policy results. No ROS needed.

The first drop is planned and recorded, all later ones replay it, whatever the basket shift (printed).
"""
import argparse
import json
import math
import os
import random
import tempfile
from pathlib import Path

from agentic_policy.basket import RELEASE, choose_grasp, grasp_height

from .sim_client import SimClient
from .skills import Arm


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tasks', type=int, nargs='+', default=list(range(10)))
    ap.add_argument('--init', type=int, default=0)
    ap.add_argument('--noise', type=float, default=0.0, help='1 = errors of 5 mm sideways, 8 mm in height, 5 mm at the basket')
    ap.add_argument('--no-replay', action='store_true', help='plan every drop')
    ap.add_argument('--python', default=os.environ.get('LIBERO_PYTHON', '/root/micromamba/envs/libero/bin/python'))
    ap.add_argument('--libero', default=os.environ.get('LIBERO_ROOT'))
    ap.add_argument('--sim', default=str(Path(__file__).resolve().parents[1] / 'sim' / 'libero_sim.py'))
    a = ap.parse_args()
    if not Path(a.sim).exists():
        from ament_index_python.packages import get_package_share_directory
        a.sim = get_package_share_directory('libero_bridge') + '/sim/libero_sim.py'
    sim, rng, good, recorded = SimClient(a.sim, a.python, a.libero), random.Random(a.init), 0, None
    with tempfile.TemporaryDirectory() as rec:
        arm = Arm(lambda act: sim.call('step', action=act)[0], rec)

        def err(m):
            return rng.choice((-1, 1)) * m * a.noise
        for t in a.tasks:
            arm.reset(sim.call('load', task=t, init=a.init)[0])
            log = []

            def do(name, **kw):
                r = arm.run(name, **kw)
                log.append(f"{name} {r['sim_duration']:.1f}s" + ('' if r['message'] == 'ok' else f" [{r['failure_code']} {r['message']}]"))
                return r['success']
            truth = sim.call('truth')[0]
            goal, objs = truth['target'], {}
            for n in truth['objects']:
                e = sim.call('extent', obj=n)[0]
                lo, hi = e['lo'], e['hi']
                objs[n] = dict(name=n, x=(lo[0] + hi[0]) / 2, y=(lo[1] + hi[1]) / 2, yaw=0.0, top=hi[2], size=[hi[0] - lo[0], hi[1] - lo[1]])
            b, o = objs.pop('basket'), objs.pop(goal)
            o.update(x=o['x'] + err(.005), y=o['y'] + err(.005), top=o['top'] + err(.008))
            b.update(x=b['x'] + err(.005), y=b['y'] + err(.005))
            g = choose_grasp(dict(o, z=grasp_height(o['top'])), list(objs.values()), b)
            target, used = (g['x'], g['y'], g['z'], g['yaw']), '-'
            if do('home') and do('approach', target=target) and do('grasp', target=target) and do('carry'):
                if recorded is None or a.no_replay:
                    used = 'planned'
                    do('place_at', target=(b['x'], b['y'], RELEASE, b['yaw']), record_as='drop')
                    recorded = recorded or (b['x'], b['y'])
                else:
                    used = f"replayed, basket {1000 * math.dist(recorded, (b['x'], b['y'])):.0f} mm from the recording"
                    do('replay', recording='drop')
            do('home')
            end = sim.call('truth')[0]
            moved = max(math.dist(end['objects'][n], truth['objects'][n]) for n in objs)
            good += end['success']
            print(json.dumps(dict(task=t, target=goal, success=end['success'], drop=used, grasp={k: round(v, 3) for k, v in g['grasp'].items()},
                                  yaw_deg=round(math.degrees(g['yaw'])), distractor_moved_mm=round(1000 * moved), steps=end['steps'], log=log)), flush=True)
    print(f'GROUND-TRUTH SCRIPT, init {a.init}, noise {a.noise}: {good} of {len(a.tasks)} succeed by LIBERO check_success')
    sim.close()


if __name__ == '__main__':
    main()
