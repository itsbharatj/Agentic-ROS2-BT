"""Tables for docs/STRESS_SUITE.md from the episode files. Says 'not measured' instead of guessing."""
import argparse
import json
import statistics
from pathlib import Path

from .adherence import adherence
from .checker import check
from .tasks import TASKS

ORDER = ('vlm_bt', 'vlm_skills', 'vlm_skills_plan', 'vlm_only')


def table(head, rows):
    return '\n'.join('| ' + ' | '.join(map(str, r)) + ' |' for r in [head, ['---'] * len(head), *rows])


def mean(xs, digits=1):
    xs = list(xs)
    if not xs or any(x is None for x in xs):
        return 'not measured'
    return f'{statistics.mean(xs):.{digits}f}' + (f' ({min(xs):.{digits}f}-{max(xs):.{digits}f})' if len(xs) > 1 else '')


def load(run_dir):
    m = json.loads((run_dir / 'manifest.json').read_text())
    return m, [json.loads(f.read_text()) for f in sorted((run_dir / 'episodes').glob('*.json'))]


def pairs(eps, phase, value):
    """[(seed, vlm_bt value, vlm_skills value)] for scenes both have finished."""
    v = {(e['policy'], e['scene']['seed']): value(e) for e in eps if e['phase'] == phase}
    return [(s, v['vlm_bt', s], v['vlm_skills', s]) for p, s in sorted(v) if p == 'vlm_bt' and ('vlm_skills', s) in v]


def verdict_h1(eps):
    """The rule fixed in the protocol, applied as written."""
    a0, a8 = pairs(eps, 'A0', lambda e: e['cubes_in_box']), pairs(eps, 'A8', lambda e: e['cubes_in_box'])
    if not a0 or not a8:
        return 'H1: not enough finished pairs.'
    d0, d8 = (statistics.mean(b - s for _, b, s in x) for x in (a0, a8))

    def share(policy):  # without D02: the cube lands in the moved box anyway, see the protocol
        f = [x for e in eps if e['phase'] == 'A8' and e['policy'] == policy for x in e['stress']['faults'] if x['occurred'] and x['type'] != 'D02']
        return sum(x['recovered'] for x in f) / len(f) if f else 0.0

    def false(policy):
        return sum(e['stress']['wrong_claim'] for e in eps if e['phase'] == 'A8' and e['policy'] == policy)
    worse = sum(s > b for _, b, s in a8)
    facts = (f'cubes, vlm_bt minus vlm_skills: {d0:+.2f} at 0 faults ({len(a0)} pairs), {d8:+.2f} at 8 ({len(a8)} pairs, {worse} favour vlm_skills); '
             f"recovered at 8 faults, without D02, {share('vlm_bt'):.0%} and {share('vlm_skills'):.0%}; wrong claims {false('vlm_bt')} and {false('vlm_skills')}")
    against = [t for t, c in (('more cubes', d8 < 0), ('more faults recovered', share('vlm_skills') > share('vlm_bt')), ('fewer wrong claims', false('vlm_skills') < false('vlm_bt'))) if c]
    supports = d8 - d0 >= 0.5 and worse <= 1
    word = 'mixed' if supports and against else 'supported' if supports else 'counts against' if against else 'undecided'
    return f'H1: **{word}**. {facts}.' + (f" For vlm_skills: {', '.join(against)}." if against else '')


def build(run_dir, allow_fake=False):
    m, eps = load(run_dir)
    if any(e['vlm_fake'] for e in eps) and not allow_fake:
        raise SystemExit('made with the test VLM (fake); these are not measurements')
    plan = [(s, p) for s in m['scenes'] for p in s['policies']]
    infra = len(list((run_dir / 'episodes').glob('*.infra*')))
    md = ['# Stress suite', '', f"{len(eps)} of {len(plan)} planned episodes finished. Seed {m['seed']}, model {m['model']}. Protocol: docs/STRESS_SUITE.md.", '']
    if any(e['vlm_fake'] for e in eps):
        md += ['**FAKE DATA: made with the test VLM. These are not measurements.**', '']
    if len(eps) < len(plan):
        md += ['**PARTIAL RUN.**', '']
    md += [f'Attempts broken off for infrastructure reasons and run again, not counted: {infra}. Values are mean (min-max). No significance tests: groups are small.', '',
           '## Result by the rules of the protocol', '', verdict_h1(eps), '', '## Per condition', '']
    rows = []
    for ph in dict.fromkeys(s['phase'] for s in m['scenes']):
        for p in ORDER:
            g = [e for e in eps if e['phase'] == ph and e['policy'] == p]
            if not g:
                continue
            f = [x for e in g for x in e['stress']['faults']]
            occ = [x for x in f if x['occurred']]
            rows.append([ph, p, len(g), f"{sum(e['cubes_in_box'] for e in g)}/{sum(e['cubes_total'] for e in g)}", sum(e['success'] for e in g),
                         sum(e['stress']['wrong_claim'] for e in g), f"{sum(x['recovered'] for x in occ)}/{len(occ)} ({len(f) - len(occ)} never triggered)" if f else '-',
                         mean([x['recovery_s'] for x in occ if x['recovered']]) if any(x['recovered'] for x in occ) else '-', mean(e['total_s'] for e in g),
                         mean(e['vlm_wall_s'] for e in g), mean(e['vlm_calls'] for e in g), sum(e['stress']['order_violations'] for e in g),
                         f"{sum(e['stress']['keepout_violations'] for e in g)} in {sum(e['stress']['carries'] for e in g)} carries" if ph == 'K0' else '-',
                         mean([e['stress']['rtf'] for e in g], 2)])
    md += [table(['Condition', 'Policy', 'Episodes', 'Right box', 'All right', 'Wrong claims', 'Faults recovered', 'Recovery s', 'Total s', 'VLM s', 'VLM calls',
                  'Order broken', 'Keep-out entries', 'Real-time factor'], rows), '']
    rows = []
    for t in ('D01', 'D18', 'D02', 'D08', 'plan', 'swap', 'back'):
        for p in ORDER:
            x = [x for e in eps if e['policy'] == p for x in e['stress']['faults'] if x['type'] == t and x['occurred']]
            if x:
                rows.append([t, p, f"{sum(i['recovered'] for i in x)}/{len(x)}", mean([i['recovery_s'] for i in x if i['recovered']]) if any(i['recovered'] for i in x) else '-'])
    if rows:
        md += ['## Per fault type', '', table(['Fault', 'Policy', 'Recovered', 'Recovery s'], rows), '']
    rows = []
    for ph in ('BP', 'BS'):
        for p in ORDER:
            x = [i for e in eps if e['policy'] == p and e['phase'] == ph for i in e['stress']['intrusions'] if i['occurred']]
            if x:
                kept = [i['cube_kept'] for i in x if i.get('cube')]
                never = sum(i['reaction_s'] is None for i in x)
                rows.append([ph, p, len(x), mean([i['reaction_s'] for i in x if i['reaction_s'] is not None], 2) + (f'; {never} never stood still' if never else ''),
                             mean([i['distance_m'] for i in x], 3), sum(i['moved_again'] for i in x), f'{sum(kept)}/{len(kept)}',
                             mean([i['resume_s'] for i in x if i['resume_s'] is not None])])
    if rows:
        md += ['## Intrusions', '', 'BS has a stop below the policies. On a real robot that belongs in certified safety hardware.', '',
               table(['Condition', 'Policy', 'Intrusions', 'Reaction s', 'Distance m', 'Moved again during it', 'Held cube kept', 'Moving again after s'], rows), '']
    rows = []
    for e in eps:
        if e['policy'] == 'vlm_bt' and e['details'].get('tree_xml'):
            r = check(e['details']['tree_xml'], TASKS[e['scene']['task']])
            broke = [k for k in ('order_violations', 'keepout_violations', 'wrong_claim') if e['stress'][k]] + (['wrong box'] if e['stress']['wrong_box'] else [])
            rows.append([f"s{e['scene']['index']:02d}_{e['phase']}", '; '.join(sorted({f"{f['rule']}: {f['message']}" for f in r['findings']})) or 'none', r['unsupported'] or '-',
                         ', '.join(broke) or 'none'])
    if rows:
        md += ['## Static check of the trees that ran', '', 'Every finding has to be read by a person: is it a defect or a false alarm? A rule broken in the run without a finding is a miss.', '',
               table(['Episode', 'Findings', 'Not supported', 'Broken in the run'], rows), '']
    rows = []
    for e in eps:
        a = adherence(e['details']) if e['policy'] == 'vlm_skills_plan' else None
        if a:
            rows.append([f"s{e['scene']['index']:02d}_{e['phase']}", a['planned'], a['executed'], f"{a['share_followed']:.0%}", len(a['departures']), a['unprompted'], a['first_departure'] or '-'])
    if rows:
        md += ['## Announced plan and execution', '', table(['Episode', 'Steps announced', 'Steps done', 'Done as announced', 'Departures', 'of these unprompted', 'First at step'], rows), '']
    out = run_dir / 'report'
    out.mkdir(exist_ok=True)
    (out / 'report.md').write_text('\n'.join(md))
    return out / 'report.md'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--allow-fake', action='store_true')
    a = ap.parse_args()
    print(build(a.run_dir, a.allow_fake))


if __name__ == '__main__':
    main()
