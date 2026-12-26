"""Tables and plots from the episode JSONs. Prints only what was measured, with sample sizes."""
import argparse
import csv
import json
import statistics as st
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

POLICIES = ('vlm_bt', 'vlm_only')
PHASES = ('A', 'B', 'C', 'D')
PHASE_TEXT = {'A': 'A first run', 'B': 'B new cubes', 'C': 'C box moved', 'D': 'D new cubes'}
INK, MUTED, GRID = '#191919', '#666666', '#e4e4e4'
PART = {'motion_sim_s': ('Motion', '#257de0'), 'vlm_wall_s': ('VLM', '#f47230'), 'plan_wall_s': ('Motion planning', '#00b894')}


def load(run_dir):
    eps = [json.loads(p.read_text()) | {'id': p.stem} for p in sorted((run_dir / 'episodes').glob('*.json'))]
    fake = [e['id'] for e in eps if e['vlm_fake']]
    if fake:
        raise SystemExit(f'refusing to report episodes made with the test VLM: {fake}')
    infra = [json.loads(p.read_text()) | {'id': p.name} for p in sorted((run_dir / 'episodes').glob('*.infra*'))]
    return eps, infra


def mean(values, digits=1):
    """'mean (min-max)' over the measured values; says how many were not measured."""
    v = [x for x in values if x is not None]
    if not v:
        return 'not measured' if values else '-'
    s = f'{st.mean(v):.{digits}f}'
    if len(v) > 1:
        s += f' ({min(v):.{digits}f}-{max(v):.{digits}f})'
    return s if len(v) == len(values) else f'{s}, {len(values) - len(v)} not measured'


def table(header, rows):
    return '\n'.join(['| ' + ' | '.join(header) + ' |', '|' + '---|' * len(header)] +
                     ['| ' + ' | '.join(map(str, r)) + ' |' for r in rows])


def group_row(label, eps):
    return [label, len(eps), f"{sum(e['success'] for e in eps)}/{len(eps)}",
            f"{sum(e['cubes_in_box'] for e in eps)}/{sum(e['cubes_total'] for e in eps)}",
            mean([e['total_s'] for e in eps]), mean([e['motion_sim_s'] for e in eps]), mean([e['vlm_wall_s'] for e in eps]),
            mean([e['plan_wall_s'] for e in eps]), mean([e['vlm_calls'] for e in eps]),
            mean([e['listed_cost_usd'] for e in eps], 3)]


GROUP_HEAD = ['Group', 'Episodes', 'All 4 in box', 'Cubes in box', 'Total s', 'Motion s (sim)', 'VLM s (wall)',
              'Motion planning s (wall)', 'VLM calls', 'Listed cost USD']


def drop_rows(eps):
    rows, d = [], [dict(x, phase=e['phase']) for e in eps if e['policy'] == 'vlm_bt' for x in e['drops']]
    for mode in ('planned', 'replayed'):
        every = [x for x in d if x['mode'] == mode]
        ok = [x for x in every if x['success']]
        total = [None if x['motion_sim_s'] is None or x['plan_wall_s'] is None else x['motion_sim_s'] + x['plan_wall_s'] for x in ok]
        fails = {}
        for x in every:
            if not x['success']:
                fails[x['failure_code'] or 'unknown'] = fails.get(x['failure_code'] or 'unknown', 0) + 1
        rows.append([mode, len(ok), mean(total, 2), mean([x['motion_sim_s'] for x in ok], 2),
                     mean([x['plan_wall_s'] for x in ok], 2), ', '.join(f'{k} x{v}' for k, v in fails.items()) or 'none'])
    return rows


def style(ax, ylabel):
    ax.set_ylabel(ylabel, color=MUTED)
    ax.spines[['top', 'right', 'left']].set_visible(False)
    ax.spines['bottom'].set_color(GRID)
    ax.tick_params(colors=MUTED, length=0)
    ax.yaxis.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def plot_time(eps, out):
    """Mean time per episode, stacked by where it went, one bar per phase and policy."""
    groups = [(ph, p, [e for e in eps if e['phase'] == ph and e['policy'] == p and e['total_s'] is not None])
              for ph in PHASES for p in POLICIES]
    groups = [g for g in groups if g[2]]
    if not groups:
        return False
    fig, ax = plt.subplots(figsize=(1.6 + 1.1 * len(groups), 4.2))
    x, ticks, prev = 0.0, [], None
    top = max(st.mean(e['total_s'] for e in g[2]) for g in groups)
    for ph, p, g in groups:
        x += 1.0 if ph == prev or prev is None else 1.5
        prev, base = ph, 0.0
        for key, (label, color) in PART.items():
            v = st.mean(e[key] for e in g)
            ax.bar(x, v, 0.62, bottom=base, color=color, edgecolor='white', lw=1.5, label=label if len(ticks) == 0 else None)
            base += v
        ax.scatter([x] * len(g), [e['total_s'] for e in g], s=16, color=INK, zorder=3, edgecolor='white', lw=0.8,
                   label='Single episodes (total)' if len(ticks) == 0 else None)
        ax.text(x, max(e['total_s'] for e in g) + top * 0.03, f'{base:.0f} s', ha='center', color=INK, fontsize=9)
        ticks.append((x, f'{p}\n{PHASE_TEXT[ph]}\nn={len(g)}'))
    ax.set_xticks([t[0] for t in ticks], [t[1] for t in ticks], fontsize=8)
    style(ax, 'Seconds per episode (mean)')
    ax.margins(y=0.12)
    fig.legend(*ax.get_legend_handles_labels(), loc='upper center', ncol=4, frameon=False, fontsize=8, labelcolor=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return True


def plot_calls(eps, out):
    fig, axes = plt.subplots(1, 2, figsize=(8.4, 3.6))
    color = {'vlm_bt': '#257de0', 'vlm_only': '#f47230'}
    for ax, key, label in ((axes[0], 'vlm_calls', 'VLM calls per episode'), (axes[1], 'listed_cost_usd', 'Listed cost per episode, USD')):
        for p in POLICIES:
            pts = sorted((e['scene']['index'], e[key]) for e in eps if e['policy'] == p)
            if pts:
                ax.plot(*zip(*pts), color=color[p], lw=2, marker='o', ms=8, mec='white', mew=1.5, label=p)
        idx = {e['scene']['index']: e['phase'] for e in eps}
        ax.set_xticks(sorted(idx), [f'{i}\n{idx[i]}' for i in sorted(idx)])
        ax.set_xlabel('Scene and phase', color=MUTED)
        ax.set_ylim(bottom=0)
        style(ax, label)
    fig.legend(*axes[0].get_legend_handles_labels(), loc='upper center', ncol=2, frameon=False, labelcolor=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(out, dpi=150)
    plt.close(fig)


def build(run_dir):
    eps, infra = load(run_dir)
    if not eps:
        raise SystemExit('no finished episodes')
    m = json.loads((run_dir / 'manifest.json').read_text())
    out = run_dir / 'report'
    out.mkdir(exist_ok=True)
    md = ['# vlm_bt versus vlm_only', '',
          f"{len(eps)} of {2 * len(m['scenes'])} planned episodes finished. Seed {m['seed']}, model {m['model']}, "
          f"vlm_only actions per VLM call: {m['actions_per_call']}.",
          'Values are mean (min-max). Total = motion (simulated s) + VLM (wall s) + motion planning (wall s). '
          'Cost is the list price printed by the CLI, not an amount billed.', '',
          f'Groups are small (see Episodes); differences between them are descriptive, not statistically tested.', '',
          '## Per policy', '',
          table(GROUP_HEAD, [group_row(p, [e for e in eps if e['policy'] == p]) for p in POLICIES if any(e['policy'] == p for e in eps)]), '',
          '## First runs versus later runs', '',
          'A and C are the first runs at a box position, B and D the later ones. vlm_only has no memory between runs, '
          'so its rows show the scene-to-scene spread only.', '']
    rows = []
    for p in POLICIES:
        for label, phases in (('first (A, C)', 'AC'), ('later (B, D)', 'BD')):
            g = [e for e in eps if e['policy'] == p and e['phase'] in phases]
            if g:
                rows.append(group_row(f'{p}, {label}', g))
    md += [table(GROUP_HEAD, rows), '', '## Per phase', '']
    md += [table(GROUP_HEAD, [group_row(f'{ph} {p}', g) for ph in PHASES for p in POLICIES
                              if (g := [e for e in eps if e['policy'] == p and e['phase'] == ph])]), '']
    bt = [e for e in eps if e['policy'] == 'vlm_bt']
    if bt:
        md += ['## vlm_bt: the drop segment, planned versus replayed', '',
               'One row counts single drops, not episodes. A drop is the motion from the carry pose to the box and back.', '',
               table(['Drop', 'Successful', 'Total s', 'Motion s (sim)', 'Planning s (wall)', 'Failures'], drop_rows(eps)), '',
               '## vlm_bt: tree and recording use', '',
               table(['Episode', 'New environment', 'Why', 'Tree tries', 'Planning calls s', 'Looks', 'Drops planned', 'Drops replayed'],
                     [[e['id'], 'yes' if e['details']['new_environment'] else 'no', e['details'].get('why') or '-',
                       len(e['details']['plan_tries']) or '-',
                       f"{e['vlm_by_purpose']['plan']['wall_s']:.1f}" if 'plan' in e['vlm_by_purpose'] else '-',
                       len(e['details'].get('looks', [])),
                       sum(d['mode'] == 'planned' and d['success'] for d in e['drops']),
                       sum(d['mode'] == 'replayed' and d['success'] for d in e['drops'])] for e in bt]), '']
    md += ['## Every episode', '',
           table(['Episode', 'In box', 'Policy said done', 'Total s', 'VLM calls', 'VLM retries', 'Skill failures', 'Failure'],
                 [[e['id'], f"{e['cubes_in_box']}/{e['cubes_total']}", 'yes' if e['claimed_success'] else 'no', mean([e['total_s']]),
                   e['vlm_calls'], e['retries'], ', '.join(f'{k} x{v}' for k, v in e['skill_failures'].items()) or 'none',
                   (e['failure'] or '-')[:120].replace('|', '/').replace('\n', ' ')] for e in eps]), '',
           f'Attempts that broke off for infrastructure reasons and were run again (not counted above): {len(infra)}.']
    md += [f"- {i['id']}: {i['error'][:160]}" for i in infra]
    unknown = [e['id'] for e in eps if e['total_s'] is None]
    if unknown:
        md += ['', f"Total time is unknown for {', '.join(unknown)}: at least one skill result was not reported."]
    if plot_time(eps, out / 'time.png'):
        md += ['', '![Time per episode](time.png)']
    plot_calls(eps, out / 'vlm.png')
    md += ['', '![VLM calls and cost](vlm.png)', '']
    (out / 'report.md').write_text('\n'.join(md))
    keys = ['id', 'policy', 'phase', 'cubes_in_box', 'cubes_total', 'success', 'claimed_success', 'total_s', 'motion_sim_s',
            'vlm_wall_s', 'plan_wall_s', 'vlm_calls', 'retries', 'tokens_in', 'tokens_out', 'listed_cost_usd', 'skill_calls',
            'episode_wall_s', 'failure']
    with open(out / 'episodes.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, keys, extrasaction='ignore')
        w.writeheader()
        w.writerows(eps)
    return out / 'report.md'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir', type=Path)
    print(build(ap.parse_args().run_dir))


if __name__ == '__main__':
    main()
