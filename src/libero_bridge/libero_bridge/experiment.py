"""Both policies on LIBERO's libero_object tasks, from LIBERO's own fixed initial states. Resumable like agentic_policy's runner.

Phase A is the first basket task of the run (tree is planned, drop is recorded), B all others (reuse, unless the basket
stands too far from every stored position). Episode JSON, logs, report and web console are those of agentic_policy.
"""
import argparse
import json
import math
import sys
import time

from agentic_policy import experiment as base
from agentic_policy.basket import BasketTask
from agentic_policy.library import BOX_TOL_M


def build_scenes(init_file, task_ids, inits):
    """One pass over the tasks per initial state. "cubes" and "box" are ground truth, for the report only."""
    tasks = json.loads(open(init_file).read())['tasks']
    out = []
    for k in inits:
        for t in task_ids:
            s = tasks[t]['states'][k]
            out.append(dict(index=len(out), phase='A' if not out else 'B', task=t, init=k, instruction=tasks[t]['instruction'],
                            cubes={BasketTask(tasks[t]['instruction']).target: [*s['target'], 0.0]}, box=[*s['basket'], 0.0]))
    return out


def expected_reuse(scenes, tol=BOX_TOL_M):
    """How often the library would find a stored basket position if the VLM measured without error."""
    known, reused = [], 0
    for s in scenes:
        if any(math.dist(k, s['box'][:2]) <= tol for k in known):
            reused += 1
        else:
            known.append(s['box'][:2])
    return reused


def main():
    from ament_index_python.packages import get_package_share_directory
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    base.add_common_arguments(ap)
    ap.add_argument('--tasks', type=int, nargs='+', default=list(range(10)), help='libero_object task numbers')
    ap.add_argument('--inits', type=int, nargs='+', default=[0], help="numbers of LIBERO's fixed initial states, 0..49")
    ap.add_argument('--oracle', type=float, metavar='PIXELS', help='TEST ONLY, no VLM: answers made from ground truth with this '
                    'much pixel noise. Results are marked vlm_fake and the report refuses them')
    a = ap.parse_args()
    cfg = dict(suite='libero_object', tasks=a.tasks, inits=a.inits, actions_per_call=a.actions_per_call, model=a.model if a.oracle is None else 'oracle',
               recordings_dir=str(a.recordings_dir.resolve()))
    path = a.run_dir / 'manifest.json'
    if path.exists():
        m = json.loads(path.read_text())
        diff = {k: (m.get(k), v) for k, v in cfg.items() if m.get(k) != v}
        if diff:
            raise SystemExit(f'{path} was made with other settings: {diff}. Use another --run-dir.')
    else:
        a.run_dir.mkdir(parents=True, exist_ok=True)
        scenes = build_scenes(get_package_share_directory('libero_bridge') + '/init_positions.json', a.tasks, a.inits)
        m = dict(cfg, seed='LIBERO init files', created=time.time(), scenes=scenes, expected_reuse=expected_reuse(scenes))
        base.write_json(path, m)
    print(f"{len(m['scenes'])} scenes; with perfect vision the drop could be replayed in {m['expected_reuse']} of them")

    from agentic_policy.ros_io import Ros

    from .io import LiberoIO, LiberoReferee
    make_vlm = None
    if a.oracle is not None:
        from .oracle import oracle_client
        make_vlm = oracle_client(a.oracle)
    return base.run_schedule(a, m, lambda: Ros(LiberoIO), LiberoReferee, lambda scene: BasketTask(scene['instruction']), make_vlm)


if __name__ == '__main__':
    sys.exit(main())
