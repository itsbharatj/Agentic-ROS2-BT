"""agentic-logs: read run directories on the command line, without the server. --json gives JSON (one object per line for `tail`)."""
import argparse
import json
import os
import sys
import time
from pathlib import Path

from . import api, digest, timeline
from .digest import plain, sec
from .store import STATUSES, NotFound, Store, clean


def out_json(x):
    print(json.dumps(clean(x), ensure_ascii=False, allow_nan=False, indent=1))


def cell(x):
    return '-' if x is None or x == '' else ' '.join(plain(x).split())


def table(head, rows):
    rows = [[cell(c) for c in r] for r in rows]
    width = [max(len(r[i]) for r in [head] + rows) for i in range(len(head))]
    for r in [head] + rows:
        print('  '.join(c.ljust(w) for c, w in zip(r, width)).rstrip())


def add_filters(p):
    p.add_argument('--run')
    p.add_argument('--policy')
    p.add_argument('--phase')
    p.add_argument('--status', help=f"comma-separated: {', '.join(STATUSES)}")
    p.add_argument('--failure-code', help='comma-separated')


def chosen(store, a):
    q = {k: getattr(a, k) for k in ('policy', 'phase', 'status')}
    q['failure_code'] = None if a.cmd == 'failures' else a.failure_code  # there the code selects entries, not episodes
    for r in ([store.run(a.run)] if a.run else store.runs()):
        for s in r.summaries():
            if api.match(s, q):
                yield r, s


def fake(s):
    return 'FAKE' if s['fake'] else ''


def cmd_runs(store, a):
    o = [r.overview() for r in store.runs()]
    if a.json:
        return out_json(o)
    if not o:
        print(f'no run directories in {store.root}')
        return
    table(['RUN', 'FINISHED', 'ALL BOXED', 'INFRA', 'RUNNING', 'BROKEN OFF', 'NOTE'],
          [[x['id'], f"{x['finished']}/{x['planned'] if x['planned'] is not None else '?'}", x['counts']['success'], x['counts']['infra'], x['counts']['in_progress'],
            x['counts']['unfinished'] + x['counts']['unreadable'],
            ' '.join(n for n in (fake(x), 'partial' if x['partial'] else '', *x['problems']) if n)] for x in o])


def cmd_episodes(store, a):
    eps = [s for _, s in chosen(store, a)]
    if a.json:
        return out_json(eps)
    table(['EPISODE', 'STATUS', 'BOXED', 'TOTAL', 'MOTION', 'VLM', 'PLANNING', 'CALLS', 'FAILURE CODES', 'NOTE'],
          [[s['id'], s['status'], '-' if s['cubes_in_box'] is None else f"{s['cubes_in_box']}/{s['cubes_total']}",
            *(('-' if s[k] is None else sec(s[k])) for k in ('total_s', 'motion_sim_s', 'vlm_wall_s', 'plan_wall_s')), s['vlm_calls'],
            ','.join(s['failure_codes']), ' '.join(x for x in (fake(s), 'see problems' if s['problems'] else '') if x)] for s in eps])


def cmd_show(store, a):
    if a.id.rpartition(':')[2].isdigit():  # a VLM call
        r, stem, rec = store.call(a.id)
        c = timeline.call_view(r, stem, rec, full=True)
        if a.json:
            return out_json(c)
        print(f"VLM call {c['id']}{'  FAKE' if c.get('fake') else ''}\npurpose {cell(c.get('purpose'))}, attempt {c.get('attempt')}, {sec(c.get('wall_s'))}, "
              f"{c.get('tokens_in')} tokens in, {c.get('tokens_out')} out\nimage {r.image(stem, rec) or 'none'}\n{digest.QUOTE_NOTE}")
        for name in ('error', 'prompt'):
            print(f'\n{name.upper()}')
            print('\n'.join('> ' + line for line in plain(c.get(name) or 'none').splitlines()))
        print('\nANSWER')
        print('\n'.join('> ' + line for line in plain(json.dumps(c.get('output'), indent=1, ensure_ascii=False)).splitlines()))
        return
    if any(r.id == a.id for r in store.runs()):
        r = store.run(a.id)
        return out_json(r.overview()) if a.json else print(digest.run(r, a.max_chars), end='')
    r, ep = store.episode(a.id)
    if a.json:
        return out_json(dict(summary=r.summary(ep), timeline=timeline.build(r, ep)))
    print(digest.episode(r, ep, a.max_chars), end='')


def cmd_failures(store, a):
    want = set(a.failure_code.split(',')) if a.failure_code else None
    items = [f for r, s in chosen(store, a) for f in api.failures(r, s['episode'], s) if not want or f['failure_code'] in want]
    if a.json:
        return out_json(items)
    for f in items:
        note = ' (expected: nothing recorded yet)' if f['expected'] else ''
        print(f"{f['episode']}{' FAKE' if f['fake'] else ''}  {'' if f['t_s'] is None else 't=%.1f ' % f['t_s']}{f['kind']} {cell(f['what'])}: "
              f"{f['failure_code']}{note}{'  after ' + f['vlm_call'] if f['vlm_call'] else ''}")
        if f['message']:
            print('  ' + digest.quoted(f['message']))
    if not items:
        print('no failures')


def cmd_calls(store, a):
    r, ep = store.episode(a.id)
    stem, calls = timeline.episode_calls(r, ep)
    items = [timeline.call_view(r, stem, c, a.full, ep) for c in calls if (not a.errors or c.get('error')) and (not a.purpose or c.get('purpose') == a.purpose)]
    if a.json:
        return out_json(items)
    table(['CALL', 'PURPOSE', 'TRY', 'LATENCY', 'IN', 'OUT', 'RESULT'],
          [[c['id'], c.get('purpose'), c.get('attempt'), sec(c.get('wall_s')), c.get('tokens_in'), c.get('tokens_out'),
            'ERROR ' + digest.quoted(c['error'], 100) if c['error'] else digest._answer(c)[:110]] for c in items])


def cmd_tail(store, a):
    """Print new VLM calls and results as they appear."""
    seen, first = set(), True
    while True:
        new = []
        for r in ([store.run(a.run)] if a.run else store.runs()):
            for s in r.summaries():
                stem, calls = timeline.episode_calls(r, s['episode'])
                for c in calls:
                    new.append((c.get('t') or 0, timeline.call_id(r, stem, c), dict(type='vlm_call', **timeline.call_view(r, stem, c, attempt=s['episode']))))
                if s['status'] not in ('in_progress', 'unfinished'):
                    new.append((s['last_activity'] or 0, f"{s['id']} {s['status']}", dict(type='episode', **s)))
        new = sorted((n for n in new if n[1] not in seen), key=lambda n: n[0])
        seen |= {n[1] for n in new}
        for _, _, d in new[-a.lines:] if first else new:
            if a.json:
                print(json.dumps(clean(d), ensure_ascii=False, allow_nan=False))
            elif d['type'] == 'episode':
                print(f"{'FAKE ' if d['fake'] else ''}EPISODE {d['id']}: {digest.outcome(d)}")
            else:
                print(f"{'FAKE ' if d.get('fake') else ''}{d['id']} {cell(d.get('purpose'))} {sec(d.get('wall_s'))}: "
                      f"{'ERROR ' + digest.quoted(d['error'], 160) if d['error'] else digest._answer(d)}")
        sys.stdout.flush()
        if a.once:
            return
        first = False
        time.sleep(a.interval)


def main(argv=None):
    ap = argparse.ArgumentParser(prog='agentic-logs', description=__doc__)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--json', action='store_true', default=argparse.SUPPRESS, help='JSON output')
    common.add_argument('--runs-dir', type=Path, default=argparse.SUPPRESS,
                        help='a run directory, or a directory of them (default: $AGENTIC_RUNS_DIR or ./runs)')
    for x in common._actions:
        ap._add_action(x)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('runs', parents=[common], help='all runs')
    add_filters(sub.add_parser('episodes', parents=[common], help='episodes, with filters'))
    p = sub.add_parser('show', parents=[common], help='digest of a run or an episode, or one VLM call')
    p.add_argument('id')
    p.add_argument('--max-chars', type=int, default=digest.MAX_CHARS)
    add_filters(sub.add_parser('failures', parents=[common], help='everything that failed, with the VLM call before it'))
    p = sub.add_parser('vlm-calls', parents=[common], help='VLM calls of one episode')
    p.add_argument('id')
    p.add_argument('--purpose')
    p.add_argument('--errors', action='store_true', help='only failed calls')
    p.add_argument('--full', action='store_true', help='with prompts (JSON only)')
    p = sub.add_parser('tail', parents=[common], help='follow new VLM calls and results')
    p.add_argument('--run')
    p.add_argument('-n', '--lines', type=int, default=10, help='entries to start with')
    p.add_argument('--interval', type=float, default=2.0)
    p.add_argument('--once', action='store_true', help='print the latest entries and exit')
    a = ap.parse_args(argv)
    a.json = getattr(a, 'json', False)
    store = Store(getattr(a, 'runs_dir', None) or os.environ.get('AGENTIC_RUNS_DIR') or 'runs')
    if not store.root.is_dir():
        print(f'agentic-logs: no directory {store.root}', file=sys.stderr)
        return 2
    try:
        dict(runs=cmd_runs, episodes=cmd_episodes, show=cmd_show, failures=cmd_failures, tail=cmd_tail, **{'vlm-calls': cmd_calls})[a.cmd](store, a)
    except NotFound as e:
        print(f'agentic-logs: {e.args[0]}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    except BrokenPipeError:  # e.g. | head
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
    return 0


if __name__ == '__main__':
    sys.exit(main())
