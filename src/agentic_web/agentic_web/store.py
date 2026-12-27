"""Read run directories written by agentic_policy. Read-only, and tolerant: files may be missing, partial or broken.

Ids:  run      directory name                     run1
      episode  <run>:<file stem>                  run1:s00_A_vlm_bt      (a result, running or unfinished)
      attempt  <run>:<stem>.infraN                run1:s00_A_vlm_bt.infra1  (infrastructure error, not a result)
      call     <run>:<stem>:<line in calls.jsonl> run1:s00_A_vlm_bt:12   (line numbers start at 1 and never change)
"""
import json
import math
import re
import threading
import time
from pathlib import Path
from urllib.parse import quote

POLICIES = ('vlm_bt', 'vlm_only')
STATUSES = ('success', 'incomplete', 'infra', 'in_progress', 'unfinished', 'unreadable')
STATUS_TEXT = {
    'success': 'all cubes in the box', 'incomplete': 'finished, not all cubes in the box',
    'infra': 'infrastructure error, not a result', 'in_progress': 'running now (no result file yet)',
    'unfinished': 'broke off without a result', 'unreadable': 'result file cannot be read'}
# bt_executor failure codes that say nothing about the policy (same list as agentic_policy.ros_io, which needs ROS to import).
INFRA_CODES = ('server_unavailable', 'cancel_unconfirmed', 'tree_exception', 'canceled')
STALE_S = 1800  # an episode without a result and without log activity for this long is not called running any more
STEM = re.compile(r's(\d+)_([A-Za-z0-9]+)_(.+)')
INFRA = re.compile(r'(.+)\.infra(\d+)')
ATTEMPT = re.compile(r'\w[\w.-]*')  # becomes a file name
CODE = re.compile(r'[a-z][a-z0-9_]{0,40}')


class NotFound(KeyError):
    pass


def num(x):
    """A finite number, else None. True/False are not numbers here."""
    return x if isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) else None


def as_dict(x):
    return x if isinstance(x, dict) else {}


def dicts(x):
    """The dict items of a list; anything else becomes []."""
    return [i for i in x if isinstance(i, dict)] if isinstance(x, list) else []


def clean(x):
    """JSON-safe copy: NaN and infinity become null (browsers reject them)."""
    if isinstance(x, dict):
        return {str(k): clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    return None if isinstance(x, float) and not math.isfinite(x) else x


def failure_code(text):
    """Leading code of a failure text: 'planning_failed: no valid tree' -> 'planning_failed'."""
    text = str(text or '').strip()
    if not text:
        return ''
    head = text.split(':')[0].strip().replace(' ', '_').lower()
    return head if CODE.fullmatch(head) else 'other'


class Cache:
    """Parsed files, keyed by path, valid while mtime and size stay the same."""

    def __init__(self):
        self.data, self.lock = {}, threading.Lock()

    def get(self, path, parse):
        s = path.stat()
        key = (s.st_mtime_ns, s.st_size, s.st_ino)
        with self.lock:
            hit = self.data.get((path, parse))
        if hit and hit[0] == key:
            return hit[1]
        value = parse(path)
        with self.lock:
            self.data[(path, parse)] = (key, value)
        return value


def parse_json(path):
    """-> (value, error)"""
    try:
        d = json.loads(path.read_text(errors='replace'))
    except (ValueError, RecursionError) as e:
        return None, f'{path.name}: not valid JSON ({e})'
    return (d, '') if isinstance(d, dict) and d else (None, f'{path.name}: expected a JSON object with data')


def parse_lines(path):
    """A .jsonl file -> (records with 'line', problems). A last line without newline is still being written."""
    out, problems = [], []
    text = path.read_text(errors='replace')
    lines = text.split('\n')
    tail = lines.pop()
    for i, line in enumerate(lines, 1):
        if not line.strip():
            continue
        try:
            d = json.loads(line)
            if not isinstance(d, dict):
                raise ValueError('not an object')
        except (ValueError, RecursionError) as e:
            problems.append(f'{path.name} line {i} is broken: {e}')
            continue
        out.append(dict(d, line=i))
    if tail.strip():
        problems.append(f'{path.name} line {len(lines) + 1} is incomplete (still being written, or cut off)')
    return out, problems


class Run:
    def __init__(self, path, cache):
        self.path, self.id, self.cache = path, path.name, cache

    # -- files
    def _json(self, path):
        try:
            return self.cache.get(path, parse_json)
        except OSError as e:
            return None, f'{path.name}: {e.strerror or e}'

    def _files(self, sub, pattern='*'):
        try:
            return sorted(p for p in (self.path / sub).glob(pattern) if p.is_file())
        except OSError:
            return []

    def inside(self, path):
        """The path if it is an existing file inside this run directory (after following links), else None."""
        try:
            real = path.resolve(strict=True)
        except (OSError, RuntimeError, ValueError):
            return None
        return real if real.is_file() and real.is_relative_to(self.path.resolve()) else None

    @property
    def manifest(self):
        return self._json(self.path / 'manifest.json') if (self.path / 'manifest.json').exists() else (None, 'no manifest.json')

    def planned(self):
        """Episode stems in the manifest, in scene order."""
        return [f"s{s['index']:02d}_{s['phase']}_{p}" for s in dicts(as_dict(self.manifest[0]).get('scenes'))
                if isinstance(s.get('index'), int) and 'phase' in s for p in s.get('policies') or POLICIES]

    def marker(self):
        """(stem, time) of the episode the runner is working on, from before_episode/episode."""
        f = self.path / 'before_episode' / 'episode'
        try:
            return Path(f.read_text().strip()).stem, f.stat().st_mtime
        except OSError:
            return None, None

    def running_attempt(self):
        """attempt_id the runner is working on, '' if it does not log one."""
        try:
            return (self.path / 'before_episode' / 'attempt').read_text().strip()
        except (OSError, ValueError):
            return ''

    def stems(self):
        """All episode ids (without run) that left a trace: results, infra attempts, VLM logs, the marker."""
        results = {p.stem for p in self._files('episodes', '*.json')}
        infra = {p.name for p in self._files('episodes', '*.infra*') if INFRA.fullmatch(p.name)}
        try:
            logs = {p.name for p in (self.path / 'vlm').iterdir() if p.is_dir()}
        except OSError:
            logs = set()
        current = self.marker()[0]
        done = results | {INFRA.fullmatch(i)[1] for i in infra}
        open_ = {s for s in logs | ({current} if current else set()) if s not in results and (s not in done or s == current)}
        # An infra attempt followed by a killed one leaves calls that belong to neither.
        open_ |= {s for s in logs - results - open_ if self.attribution(s).get(s)}
        return sorted(results | infra | open_)

    def calls(self, stem):
        """All logged calls of an episode over all attempts -> (records, problems)."""
        f = self.path / 'vlm' / stem / 'calls.jsonl'
        if not f.exists():
            return [], []
        try:
            return self.cache.get(f, parse_lines)
        except OSError as e:
            return [], [f'calls.jsonl: {e}']

    def attribution(self, stem):
        """calls.jsonl keeps growing over repeated attempts. Records carry the attempt_id of their attempt.

        Logs from before attempt_id existed: match blocks to attempts by the call count and VLM time each attempt reported.
        -> {episode or attempt id: [records], 'rest': [records], 'exact': bool}
        """
        every = self.calls(stem)[0]
        recs = [r for r in every if not r.get('attempt_id')]
        tagged = [r for r in every if r.get('attempt_id')]
        out, exact = {}, True

        def by_id(d):
            nonlocal tagged
            mine = [r for r in tagged if r['attempt_id'] == d['attempt_id']]
            tagged = [r for r in tagged if r['attempt_id'] != d['attempt_id']]
            return mine

        def same(block, d):
            want = num(d.get('vlm_wall_s'))
            return want is None or abs(sum(num(r.get('wall_s')) or 0 for r in block) - want) < 1e-3
        d = self._json(self.path / 'episodes' / f'{stem}.json')[0] if (self.path / 'episodes' / f'{stem}.json').exists() else None
        if d and d.get('attempt_id'):
            out[stem] = by_id(d)
        elif d:
            n = num(d.get('vlm_calls'))
            n = len(recs) if n is None else int(n)
            cut = max(0, len(recs) - max(0, n))
            out[stem], recs = recs[cut:], recs[:cut]
            exact = len(out[stem]) == n and same(out[stem], d)
        pos, rest = 0, []
        for f in sorted(self._files('episodes', f'{stem}.infra*'), key=lambda p: (len(p.name), p.name)):
            i = as_dict(self._json(f)[0])
            if i.get('attempt_id'):
                out[f.name] = by_id(i)
                continue
            n = int(num(i.get('vlm_calls')) or 0)
            at = next((s for s in range(pos, len(recs) - n + 1) if same(recs[s:s + n], i)), None)
            if at is None:
                exact, at = False, pos
            rest += recs[pos:at]
            out[f.name] = recs[at:at + n]
            pos = at + n
        rest += recs[pos:]
        rest = sorted(rest + tagged, key=lambda r: r['line'])  # left: the running attempt, and attempts that were killed
        current, since = self.marker()
        if not d and rest:
            if current == stem:
                now = self.running_attempt()
                mine = [r for r in rest if (r.get('attempt_id') == now if now else (num(r.get('t')) or 0) >= since - 1)]
                out[stem], rest = mine, [r for r in rest if r not in mine]
            else:
                out[stem], rest = rest, []
        return dict(out, rest=rest, exact=exact)

    # -- episodes
    def record(self, ep):
        """-> (raw record, error) of a result or an infra attempt; ({}, '') if there is no file yet."""
        name = ep if INFRA.fullmatch(ep) else f'{ep}.json'
        f = self.path / 'episodes' / name
        return self._json(f) if f.exists() else ({}, '')

    def attempt_id(self, ep):
        """attempt_id of a result, an infra attempt, or the running or last unfinished attempt; None if not logged."""
        d = as_dict(self.record(ep)[0])
        got = d.get('attempt_id')
        if not d and not INFRA.fullmatch(ep):
            if self.marker()[0] == ep:
                got = self.running_attempt()
            else:
                calls = self.attribution(ep).get(ep) or [{}]
                got = calls[-1].get('attempt_id')
        return got if isinstance(got, str) and ATTEMPT.fullmatch(got) else None

    def events_file(self, ep):
        """/bt/events of this attempt, written line by line as they arrived; None if there is no such file."""
        a = self.attempt_id(ep)
        return self.inside(self.path / 'events' / f'{a}.jsonl') if a else None

    def logged_events(self, ep):
        f = self.events_file(ep)
        try:
            return [{k: v for k, v in e.items() if k != 'line'} for e in self.cache.get(f, parse_lines)[0]] if f else []
        except OSError:
            return []

    def video(self, ep):
        return None if INFRA.fullmatch(ep) else self.inside(self.path / 'videos' / f'{ep}.mp4')

    def image(self, stem, rec):
        """Image of a call. Only the file name of the logged path is used, looked up in this episode's own directory."""
        name = rec.get('image')
        if not isinstance(name, str) or not name:
            return None
        name = name.replace('\\', '/').split('/')[-1]
        if not re.fullmatch(r'[\w.-]+\.(png|jpe?g)', name):
            return None
        return self.inside(self.path / 'vlm' / stem / 'images' / name)

    def summary(self, ep):
        m = INFRA.fullmatch(ep)
        stem = m[1] if m else ep
        d, error = self.record(ep)
        problems = [error] if error else []
        owner = self.attribution(stem)
        calls, call_problems = owner.get(ep, []), self.calls(stem)[1]
        problems += call_problems
        if len(self.calls(stem)[0]) and not owner['exact']:
            problems.append('VLM calls could not be matched exactly to this attempt (this log has no attempt ids)')
        if as_dict(d).get('failure') and failure_code(d['failure']) in INFRA_CODES and not m:
            problems.append(f"the failure code {failure_code(d['failure'])} is an infrastructure code, but this was logged as a result")
        now, running = time.time(), self.marker()[0] == stem
        activity = max([self.marker()[1] or 0 if running else 0] +
                       [(num(r.get('t')) or 0) + (num(r.get('wall_s')) or 0) for r in calls] +
                       [num(as_dict(d).get('episode_wall_end')) or 0] + [f.stat().st_mtime for f in [self.events_file(ep)] if f and not d])
        if error:
            status = 'unreadable'
        elif m:
            status = 'infra'
        elif d:
            status = 'success' if d.get('success') is True else 'incomplete'
        else:
            status = 'in_progress' if running and now - activity < STALE_S else 'unfinished'
        d = as_dict(d)
        named = STEM.fullmatch(stem)
        scene = as_dict(d.get('scene'))
        details = as_dict(d.get('details'))
        fake = bool(d.get('vlm_fake')) or any(r.get('fake') for r in calls) or bool(as_dict(self.manifest[0]).get('fake'))
        skill_failures = {str(k): num(v) for k, v in as_dict(d.get('skill_failures')).items()}
        codes = set(skill_failures)
        codes |= {str(e['failure_code']) for e in dicts(details.get('events')) if e.get('failure_code')}
        code = failure_code(d.get('failure')) if not m else ''
        codes |= {code} if code else set()
        s = dict(
            id=f'{self.id}:{ep}', run=self.id, episode=ep, status=status, status_text=STATUS_TEXT[status],
            is_result=status in ('success', 'incomplete'), fake=fake,
            policy=d.get('policy') or (named[3] if named else None), phase=d.get('phase') or (named[2] if named else None),
            scene_index=num(scene.get('index')) if scene else (int(named[1]) if named else None),
            model=d.get('model') or next((r.get('model') for r in calls), None),
            cubes_in_box=num(d.get('cubes_in_box')), cubes_total=num(d.get('cubes_total')),
            claimed_success=d.get('claimed_success'), failure=str(d.get('failure') or ''), failure_code=code,
            failure_codes=sorted(codes), skill_failures=skill_failures, skill_calls=num(d.get('skill_calls')),
            error=str(d.get('error') or ''),
            **{k: num(d.get(k)) for k in ('total_s', 'motion_sim_s', 'vlm_wall_s', 'plan_wall_s', 'vlm_calls', 'retries', 'vlm_errors',
                                          'tokens_in', 'tokens_out', 'listed_cost_usd', 'episode_wall_s')},
            new_environment=details.get('new_environment'),
            attempt_id=self.attempt_id(ep), started=num(d.get('episode_wall_start')) or next((num(r.get('t')) for r in calls), None), last_activity=activity or None,
            has_video=self.video(ep) is not None, problems=problems)
        if not d:  # nothing written yet: count what is in the VLM log so far
            s.update(vlm_calls=len(calls), vlm_wall_s=sum(num(r.get('wall_s')) or 0 for r in calls),
                     retries=sum(bool(r.get('retry')) for r in calls), vlm_errors=sum(bool(r.get('error')) for r in calls),
                     tokens_in=sum(num(r.get('tokens_in')) or 0 for r in calls),
                     tokens_out=sum(num(r.get('tokens_out')) or 0 for r in calls),
                     listed_cost_usd=sum(num(r.get('listed_cost_usd')) or 0 for r in calls))
        base = f'/api/episodes/{quote(s["id"], safe=":")}'
        s['links'] = dict(self=base, digest=f'{base}/digest.md', timeline=f'{base}/timeline', tree=f'{base}/tree', raw=f'{base}/raw',
                          vlm_calls=f'/api/vlm-calls?episode={quote(s["id"], safe=":")}',
                          video=f'{base}/video' if s['has_video'] else None, page=f'/#/episode/{quote(s["id"], safe=":")}')
        return s

    def summaries(self):
        return [self.summary(e) for e in self.stems()]

    def overview(self, eps=None):
        eps = self.summaries() if eps is None else eps
        m, error = self.manifest
        m = as_dict(m)
        planned, counts = self.planned(), {s: sum(e['status'] == s for e in eps) for s in STATUSES}
        finished = counts['success'] + counts['incomplete']
        done = {e['episode'] for e in eps if e['is_result']}
        base = f'/api/runs/{quote(self.id)}'
        return dict(
            id=self.id, path=str(self.path), fake=any(e['fake'] for e in eps) or bool(m.get('fake')),
            created=num(m.get('created')), last_activity=max([e['last_activity'] or 0 for e in eps], default=0) or None,
            planned=len(planned) or None, finished=finished,
            partial=(finished < len(planned)) if planned else None, pending=[p for p in planned if p not in done],
            counts=counts, settings={k: v for k, v in m.items() if k not in ('scenes', 'created')},
            problems=[error] if error else [],
            links=dict(self=base, digest=f'{base}/digest.md', compare=f'{base}/compare', compare_md=f'{base}/compare.md',
                       episodes=f'/api/episodes?run={quote(self.id)}', page=f'/#/run/{quote(self.id)}'))


def is_run(d):
    return d.is_dir() and ((d / 'manifest.json').is_file() or (d / 'episodes').is_dir())


class Store:
    """One run directory, or a directory that contains run directories."""

    def __init__(self, root):
        self.root, self.cache = Path(root), Cache()

    def runs(self):
        if is_run(self.root):
            return [Run(self.root.resolve(), self.cache)]
        try:
            return [Run(d, self.cache) for d in sorted(self.root.iterdir()) if is_run(d)]
        except OSError:
            return []

    def run(self, run_id):
        for r in self.runs():  # looked up in the listing, never joined into a path
            if r.id == run_id:
                return r
        raise NotFound(f'no run {run_id!r}')

    def episode(self, ep_id):
        """-> (Run, id inside the run). The run part may be left out if only one run has that episode."""
        run_id, _, ep = ep_id.rpartition(':')
        runs = [self.run(run_id)] if run_id else self.runs()
        hits = [r for r in runs if ep in r.stems()]
        if len(hits) > 1:
            raise NotFound(f'{ep!r} exists in several runs, use one of: ' + ', '.join(f'{r.id}:{ep}' for r in hits))
        if not hits:
            raise NotFound(f'no episode {ep_id!r}')
        return hits[0], ep

    def call(self, call_id):
        """-> (Run, stem, record)"""
        ep_id, _, line = call_id.rpartition(':')
        run_id, _, stem = ep_id.rpartition(':')
        for r in ([self.run(run_id)] if run_id else self.runs()):
            if stem in {INFRA.sub(r'\1', s) for s in r.stems()}:
                for rec in r.calls(stem)[0]:
                    if str(rec['line']) == line:
                        return r, stem, rec
        raise NotFound(f'no VLM call {call_id!r}')
