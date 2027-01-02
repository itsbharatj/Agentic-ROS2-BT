"""Run both policies on identical seeded scenes. Resumable: one JSON per episode, finished ones are skipped.

Phases: A first run in a new environment, B same box with new cubes, C box moved, D box stays there with new cubes.
Ground truth is used here only, for reset and scoring.
"""
import argparse
import json
import shutil
import sys
import time
import traceback
from pathlib import Path

from . import policy_vlm_bt, policy_vlm_only, policy_vlm_skills
from .attempt import Attempt
from .library import Library
from .metrics import by_purpose, drops, failure_codes, split_time
from .scenes import BOX_HOME, BOX_MOVED, build_scenes
from .vlm import DEFAULT_CAP, DEFAULT_MODEL, CallBudget, VLMClient, VLMUnavailable

POLICIES = ('vlm_bt', 'vlm_only')


def schedule(scenes, policies=POLICIES):
    """The policies take turns in going first (with two: vlm_bt on even scenes, vlm_only on odd ones)."""
    return [(s, p) for s in scenes for k in [s['index'] % len(policies)] for p in (*policies[k:], *policies[:k])]


def write_json(path, d):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(d, indent=1))
    tmp.replace(path)


def episode_path(run_dir, scene, policy):
    return run_dir / 'episodes' / f"s{scene['index']:02d}_{scene['phase']}_{policy}.json"


def load_manifest(run_dir, cfg):
    """Fix the configuration on the first call; refuse to mix configurations in one run directory."""
    run_dir.mkdir(parents=True, exist_ok=True)
    path = run_dir / 'manifest.json'
    if path.exists():
        old = json.loads(path.read_text())
        diff = {k: (old.get(k), v) for k, v in cfg.items() if old.get(k) != v}
        if diff:
            raise SystemExit(f'{path} was made with other settings: {diff}. Use another --run-dir.')
        return old
    m = dict(cfg, created=time.time(), scenes=build_scenes(cfg['seed'], cfg['n_b'], cfg['n_d'], cfg['box_home'], cfg['box_moved']))
    write_json(path, m)
    return m


def run_episode(io, referee, vlm, scene, policy, library, actions_per_call=1, max_steps=policy_vlm_only.MAX_STEPS, task=None,
                attempt=None):
    """InfraError and VLMUnavailable pass through: such an episode is not a result."""
    r = io.skill('home')  # drops whatever the last episode left in the gripper, before the reset
    if not r['success']:
        raise infra_error()(f"arm could not go home before the reset: {r['failure_code']} {r['message']}")
    referee.reset(scene)
    io.sleep_sim(1.0)
    start = referee.truth()
    if start['in_box']:
        raise infra_error()(f"reset left cubes in the box: {start['in_box']}")
    if attempt:
        attempt.start()
    since, t0 = len(vlm.calls), time.monotonic()
    if policy == 'vlm_bt':
        out = policy_vlm_bt.run(io, vlm, library, task=task)
    elif policy == 'vlm_skills':
        out = policy_vlm_skills.run(io, vlm, library, task)
    else:
        out = policy_vlm_only.run(io, vlm, max_steps=max_steps, actions_per_call=actions_per_call, task=task)
    wall = time.monotonic() - t0
    if attempt:
        attempt.end()
    io.status('finished')
    io.sleep_sim(1.0)
    end = referee.truth()
    calls = vlm.calls[since:]
    totals = vlm.totals(since)
    n = len(scene['cubes'])
    return dict(attempt.fields() if attempt else {}, scene=scene, policy=policy, phase=scene['phase'], vlm_fake=vlm.fake, model=vlm.model,
                cubes_in_box=len(end['in_box']), cubes_total=n, success=len(end['in_box']) == n,
                claimed_success=out['claimed_success'], failure=out['failure'],
                **split_time(out['skills'], totals), **totals, vlm_by_purpose=by_purpose(calls),
                skill_calls=len(out['skills']), skill_failures=failure_codes(out['skills']), drops=drops(out['skills']),
                episode_wall_s=wall, truth_start=start, truth_end=end, details=out)


class Snapshot:
    """Library and recordings as they were before an episode; put back unless the episode produced a result."""

    def __init__(self, run_dir, rec_dir):
        self.dir, self.pairs = run_dir / 'before_episode', [('library', run_dir / 'library'), ('recordings', rec_dir)]

    def take(self, episode_file, attempt_id=None):
        shutil.rmtree(self.dir, ignore_errors=True)
        self.dir.mkdir()
        for name, src in self.pairs:
            src.mkdir(parents=True, exist_ok=True)
            shutil.copytree(src, self.dir / name)
        if attempt_id:
            (self.dir / 'attempt').write_text(attempt_id)  # so that readers can tell which try is running
        (self.dir / 'episode').write_text(str(episode_file.resolve()))  # written last: marks the copy as complete

    def settle(self):
        mark = self.dir / 'episode'
        if mark.exists() and not Path(mark.read_text()).exists():
            for name, dst in self.pairs:
                for f in dst.glob('*'):  # keep the directory itself: the skill server may hold it
                    shutil.rmtree(f) if f.is_dir() else f.unlink()
                shutil.copytree(self.dir / name, dst, dirs_exist_ok=True)
        shutil.rmtree(self.dir, ignore_errors=True)


def infra_error():
    from .ros_io import InfraError
    return InfraError


def add_common_arguments(ap):
    ap.add_argument('--run-dir', type=Path, required=True)
    ap.add_argument('--recordings-dir', type=Path, required=True, help='same path as the skill server parameter')
    ap.add_argument('--actions-per-call', type=int, default=1, help='vlm_only; more than 1 changes the baseline, so say so')
    ap.add_argument('--model', default=DEFAULT_MODEL)
    ap.add_argument('--max-episodes', type=int, default=1, help='episodes to run in this invocation')
    ap.add_argument('--call-cap', type=int, default=DEFAULT_CAP, help='real VLM calls allowed in this process')
    ap.add_argument('--video', action='store_true')
    ap.add_argument('--list', action='store_true', help='show progress and exit')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_arguments(ap)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--n-b', type=int, default=3)
    ap.add_argument('--n-d', type=int, default=2)
    ap.add_argument('--box-home', type=float, nargs=3, default=BOX_HOME)
    ap.add_argument('--box-moved', type=float, nargs=3, default=BOX_MOVED)
    a = ap.parse_args()
    return run_schedule(a, load_manifest(a.run_dir, make_config(a)))


def make_config(a):
    return dict(seed=a.seed, n_b=a.n_b, n_d=a.n_d, box_home=list(a.box_home), box_moved=list(a.box_moved),
                actions_per_call=a.actions_per_call, model=a.model, recordings_dir=str(a.recordings_dir.resolve()))


def run_schedule(a, m, open_ros=None, make_referee=None, task_of=lambda scene: None, make_vlm=None, policies=POLICIES,
                 before=lambda: None):
    """Run what is left of a manifest's scenes. The arguments after m are for another cell (see libero_bridge); before() runs
    ahead of each episode."""
    Snapshot(a.run_dir, a.recordings_dir).settle()  # after a killed run
    (a.run_dir / 'episodes').mkdir(exist_ok=True)
    plan = schedule(m['scenes'], policies)
    todo = [(s, p) for s, p in plan if not episode_path(a.run_dir, s, p).exists()]
    print(f'{len(plan) - len(todo)}/{len(plan)} episodes done')
    if a.list or not todo:
        for s, p in todo:
            print('todo', episode_path(a.run_dir, s, p).stem)
        return 0

    from std_msgs.msg import String

    from .ros_io import InfraError, Referee, Ros
    budget = CallBudget(a.call_cap)
    with (open_ros or Ros)() as io:
        referee = (make_referee or Referee)(io)
        for scene, policy in todo[:a.max_episodes]:
            path = episode_path(a.run_dir, scene, policy)
            log = a.run_dir / 'vlm' / path.stem
            vlm = make_vlm(log, referee, scene) if make_vlm else VLMClient(log, model=a.model, budget=budget)
            attempt = Attempt(path.stem, a.run_dir)
            vlm.attempt_id = attempt.id
            events = io.create_subscription(String, '/bt/events', attempt.on_event, 1000)
            snap = Snapshot(a.run_dir, a.recordings_dir)
            snap.take(path, attempt.id)
            before()
            library = Library(a.run_dir / 'library', a.recordings_dir)
            rec = None
            try:
                if a.video:
                    from .video import Recorder
                    rec = Recorder(io, a.run_dir / 'videos' / f'{path.stem}.mp4', path.stem)
                ep = run_episode(io, referee, vlm, scene, policy, library, a.actions_per_call, task=task_of(scene), attempt=attempt)
            except (InfraError, VLMUnavailable) as e:
                # Kept for the report, but not a result: the next invocation runs the episode again.
                if attempt.wall_start and not attempt.wall_end:
                    attempt.end()
                snap.settle()  # e.g. a first run stays a first run
                n = len(list((a.run_dir / 'episodes').glob(f'{path.stem}.infra*')))
                write_json(a.run_dir / 'episodes' / f'{path.stem}.infra{n + 1}', dict(
                    policy=policy, phase=scene['phase'], error=str(e), trace=traceback.format_exc(), **vlm.totals(), **attempt.fields()))
                print(f'{path.stem}: infrastructure error, not counted: {e}', file=sys.stderr)
                return 3
            finally:
                io.destroy_subscription(events)
                attempt.close()
                if rec:
                    rec.close()
            write_json(path, dict(ep, **(rec.info() if rec else {})))
            snap.settle()
            total = 'unknown' if ep['total_s'] is None else f"{ep['total_s']:.0f} s"
            print(f"{path.stem}: {ep['cubes_in_box']}/{ep['cubes_total']} in box, total {total}, "
                  f"{ep['vlm_calls']} VLM calls, {ep['failure'] or 'ok'}", flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
