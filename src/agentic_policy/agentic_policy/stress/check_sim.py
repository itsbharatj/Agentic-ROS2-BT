"""Simulator check without the VLM: chosen faults or intrusions against the reference tree or the scripted skills policy.

  python -m agentic_policy.stress.check_sim --out DIR --recordings-dir DIR --task sort --policy vlm_bt --faults D01 D18 --seed 1
"""
import argparse
import json
from pathlib import Path

from ..vlm import FakeVLM
from .faults import intrusion_plan
from .oracle import responder
from .reference import TREES
from .runner import run_episode
from .tasks import TASKS, make_scene


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--recordings-dir', type=Path, required=True)
    ap.add_argument('--task', choices=TASKS, default='sort')
    ap.add_argument('--policy', default='vlm_bt')
    ap.add_argument('--faults', nargs='*', default=[])
    ap.add_argument('--after', nargs='*', type=int, help='deliveries before each fault; default 0 1 2 ...')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--step-latency', type=float, default=1.0, help='of the scripted skills policy; a real call takes about 4 s')
    ap.add_argument('--image', type=Path, help='save the overhead image at the end, arm at home')
    ap.add_argument('--tree-of', help="run another task's reference tree, e.g. to see that a rule is broken without it")
    ap.add_argument('--gate', action='store_true', help='hold the tree until it is approved: ros2 run agentic_policy approve OUT')
    a = ap.parse_args()
    from ..ros_io import Ros
    from .cell import StressIO, World
    task = TASKS[a.task]
    after = a.after or list(range(len(a.faults)))
    scene = dict(make_scene(task, a.seed), index=a.seed, phase='X', level=len(a.faults), safety_stop=False,
                 faults=[dict(id=i, type=f, after=k, angle=0.5 + i) for i, (f, k) in enumerate(zip(a.faults, after))],
                 intrusions=intrusion_plan(a.seed) if task.sensor else [])
    with Ros(StressIO) as io:
        world = World(io)

        def yaws():
            with world.lock:
                return {k: v[3] for k, v in world.poses.items()}
        world.scene = scene
        vlm = FakeVLM(a.out / 'vlm', responder(task, world.truth, yaws, io.camera(), lambda: io.dark, tree=TREES.get(a.tree_of), latency=dict(locate=5.0, step=a.step_latency)))
        gate = None
        if a.gate:
            from .gate import Gate
            gate = Gate(a.out / 'approvals', f'{a.task}_{a.seed}', task, io.status)
            print('waiting for: ros2 run agentic_policy approve', a.out, flush=True)
        ep, trace = run_episode(io, world, vlm, scene, a.policy, a.recordings_dir, gate=gate)
        if gate:
            print(f'waited {gate.waited:.1f} s for the decision')
        if a.image:
            import cv2
            io.skill('home')
            world.reset(scene)
            cv2.imwrite(str(a.image), io.image())
    a.out.mkdir(parents=True, exist_ok=True)
    name = f"{a.task}_{a.policy}_{'-'.join(a.faults) or 'none'}_{a.seed}"
    (a.out / f'{name}.json').write_text(json.dumps(ep, indent=1))
    (a.out / f'{name}.trace.json').write_text(json.dumps(trace))
    s = ep['stress']
    print(name, f"{ep['cubes_in_box']}/{ep['cubes_total']} right, claimed {ep['claimed_success']}, failure {ep['failure'] or '-'}, rtf {s['rtf']}, "
          f"motion {ep['motion_sim_s'] or 0:.0f} s, samples {len(trace)}, codes {ep['skill_failures']}, wrong box {s['wrong_box']}, order {s['order_violations']}, keepout {s['keepout_violations']}")
    for f in s['faults'] + s['intrusions']:
        print('  ', {k: v for k, v in f.items() if k not in ('wall', 'angle', 'id')})


if __name__ == '__main__':
    main()
