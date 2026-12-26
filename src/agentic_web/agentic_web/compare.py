"""The comparison of the two policies. All figures come from agentic_policy.report's own functions."""
from .store import as_dict, dicts, num

NEEDED = ('policy', 'phase', 'success', 'cubes_in_box', 'cubes_total')
OPTIONAL = ('total_s', 'motion_sim_s', 'vlm_wall_s', 'plan_wall_s', 'vlm_calls', 'listed_cost_usd')


def usable(run):
    """-> (result records report.py can work with, [{episode, reason}] left out)"""
    eps, left_out = [], []
    for ep in run.stems():
        s = run.summary(ep)
        if s['status'] == 'infra':
            continue
        if not s['is_result']:
            left_out.append(dict(episode=s['id'], reason=s['status_text']))
            continue
        d = as_dict(run.record(ep)[0])
        missing = [k for k in NEEDED if d.get(k) is None or k.startswith('cubes') and num(d.get(k)) is None]
        if missing:
            left_out.append(dict(episode=s['id'], reason='missing ' + ', '.join(missing)))
            continue
        drops = [dict(mode=x.get('mode'), success=bool(x.get('success')), failure_code=str(x.get('failure_code') or ''),
                      motion_sim_s=num(x.get('motion_sim_s')), plan_wall_s=num(x.get('plan_wall_s'))) for x in dicts(d.get('drops'))]
        eps.append(dict(d, id=ep, fake=s['fake'], drops=drops, **{k: num(d.get(k)) for k in OPTIONAL}))
    if any(e['fake'] for e in eps) and not all(e['fake'] for e in eps):  # never mix test data into real figures
        left_out += [dict(episode=f"{run.id}:{e['id']}", reason='made with the test VLM (fake)') for e in eps if e['fake']]
        eps = [e for e in eps if not e['fake']]
    return eps, left_out


def compare(run):
    from agentic_policy import report as R  # imports matplotlib, so only when needed
    eps, left_out = usable(run)
    o = run.overview()
    tables = {}

    def add(key, title, note, head, rows):
        if rows:
            tables[key] = dict(title=title, note=note, head=head, rows=rows)
    pick = lambda p, phases='ABCD': [e for e in eps if e['policy'] == p and e['phase'] in phases]  # noqa: E731
    add('policy', 'Per policy', '', R.GROUP_HEAD, [R.group_row(p, pick(p)) for p in R.POLICIES if pick(p)])
    add('first_later', 'First runs versus later runs',
        'A and C are the first runs at a box position, B and D the later ones. vlm_only has no memory between runs, so its rows '
        'show the scene-to-scene spread only.', R.GROUP_HEAD,
        [R.group_row(f'{p}, {label}', pick(p, ph)) for p in R.POLICIES
         for label, ph in (('first (A, C)', 'AC'), ('later (B, D)', 'BD')) if pick(p, ph)])
    add('phase', 'Per phase', '', R.GROUP_HEAD,
        [R.group_row(f'{ph} {p}', pick(p, ph)) for ph in R.PHASES for p in R.POLICIES if pick(p, ph)])
    if any(e['drops'] for e in eps if e['policy'] == 'vlm_bt'):
        add('drops', 'vlm_bt: the drop segment, planned versus replayed',
            'Counts single drops, not episodes. A drop is the motion from the carry pose to the box and back. '
            'A replay that failed with no_recording is the expected first try in a new environment.',
            ['Drop', 'Successful', 'Total s', 'Motion s (sim)', 'Planning s (wall)', 'Failures'], R.drop_rows(eps))
    head = f"{len(eps)} of {o['planned'] if o['planned'] is not None else 'an unknown number of'} planned episodes are in these figures."
    notes = [head, 'Values are mean (min-max). Total = motion (simulated s) + VLM (wall s) + motion planning (wall s). '
             'Cost is the list price printed by the CLI, not an amount billed.',
             'Groups are small (see Episodes); differences between them are descriptive, not statistically tested.']
    points = [dict(id=f"{run.id}:{e['id']}", policy=e['policy'], phase=e['phase'], scene=as_dict(e.get('scene')).get('index'),
                   success=e['success'], cubes_in_box=e['cubes_in_box'], cubes_total=e['cubes_total'],
                   drops=e['drops'] if e['policy'] == 'vlm_bt' else [], **{k: e[k] for k in OPTIONAL}) for e in eps]
    return dict(run=run.id, fake=o['fake'], partial=o['partial'], planned=o['planned'], finished=o['finished'], used=len(eps),
                infra_attempts=o['counts']['infra'], left_out=left_out, notes=notes, tables=tables, episodes=points)


def markdown(c):
    from agentic_policy import report as R
    md = [f"# Comparison: {c['run']}", '']
    if c['fake']:
        md += ['**FAKE DATA: made with the test VLM. These are not measurements.**', '']
    if c['partial']:
        md += [f"**PARTIAL RUN: {c['finished']} of {c['planned']} planned episodes finished.**", '']
    md += [n for n in c['notes']] + ['']
    for t in c['tables'].values():
        md += [f"## {t['title']}", ''] + ([t['note'], ''] if t['note'] else []) + [R.table(t['head'], t['rows']), '']
    if not c['tables']:
        md += ['No finished episodes to compare yet.', '']
    md += [f"Infrastructure attempts, not counted: {c['infra_attempts']}."]
    md += [f"- left out: {x['episode']}: {x['reason']}" for x in c['left_out']]
    return '\n'.join(md) + '\n'
