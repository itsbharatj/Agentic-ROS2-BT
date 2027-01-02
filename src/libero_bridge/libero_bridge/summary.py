"""Table of a LIBERO run directory: LIBERO's own success, wrong items in the basket, the policy's claim, and how each drop was made."""
import argparse
import json
from pathlib import Path


def wrong_in_basket(truth):
    x, y, _ = truth['box']
    # items that a LIBERO-Pro disturbance itself adds do not count
    return [n for n, p in truth['others'].items() if not n.startswith('perturbation_') and max(abs(p[0] - x), abs(p[1] - y)) < 0.08]


LIMIT = 280  # LIBERO's usual number of steps for this suite


def first_success(e):
    """Steps from the policy's start to the first moment at which LIBERO's check passed, as LIBERO counts success. None if never."""
    s = e['truth_end'].get('first_success')
    return None if s is None else s - e['truth_start']['control_steps']


def rows(run_dir):
    for f in sorted(Path(run_dir).glob('episodes/*.json')):
        e = json.loads(f.read_text())
        ok = [d['mode'] for d in e['drops'] if d['success']]
        yield dict(episode=f.stem, task=e['scene']['task'], init=e['scene']['init'], target=next(iter(e['scene']['cubes'])), policy=e['policy'],
                   success=e['success'], wrong=wrong_in_basket(e['truth_end']), claimed=e['claimed_success'], calls=e['vlm_calls'],
                   vlm_s=e['vlm_wall_s'], motion_s=e['motion_sim_s'], total_s=e['total_s'],
                   steps=e['truth_end']['control_steps'] - e['truth_start']['control_steps'], case=e['phase'],
                   in_280=first_success(e) is not None and first_success(e) <= LIMIT,
                   trigger=(e['truth_end'].get('disturbance') or {}).get('trigger_step'),
                   drop=('+'.join(ok) or 'none') if e['policy'] != 'vlm_only' else '-', new_tree=bool(e['details'].get('new_environment')),
                   failure=e['failure'], fake=e['vlm_fake'])


def mean(values):
    v = [x for x in values if x is not None]
    return sum(v) / len(v) if v else float('nan')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir')
    a = ap.parse_args()
    data = list(rows(a.run_dir))
    if any(r['fake'] for r in data):
        print('TEST DATA: answers came from the oracle, not from a VLM')
    for r in data:
        print(f"{r['episode']:<18} {r['target']:<18} init {r['init']:<3} success {r['success']!s:<5} wrong items {r['wrong']} claimed {r['claimed']!s:<5} "
              f"calls {r['calls']:<3} VLM {r['vlm_s']:.0f}s motion {r['motion_s'] or 0:.0f}s steps {r['steps']} within {LIMIT}: {r['in_280']!s:<5} disturbed at {r['trigger']} drop {r['drop']}"
              f"{' (new tree)' if r['new_tree'] else ''} {r['failure']}")
    for p in ('vlm_bt', 'vlm_skills', 'vlm_only'):
        d = [r for r in data if r['policy'] == p]
        if not d:
            continue
        clean = sum(r['success'] and not r['wrong'] for r in d)
        text = (f"{p}: LIBERO success {sum(r['success'] for r in d)} of {len(d)}, without a wrong item in the basket {clean} of {len(d)}, "
                f"success within {LIMIT} steps {sum(r['in_280'] for r in d)}, mean total {mean(r['total_s'] for r in d):.0f} s, mean calls {mean(r['calls'] for r in d):.1f}")
        if p == 'vlm_bt':
            text += f", episodes with a replayed drop {sum('replayed' in r['drop'] for r in d)}, new trees {sum(r['new_tree'] for r in d)}"
        print(text)


if __name__ == '__main__':
    main()
