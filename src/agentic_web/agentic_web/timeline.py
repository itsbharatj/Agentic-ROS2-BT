"""One ordered list of what happened in an episode, the behavior tree with its states, and pixel targets in VLM answers."""
import xml.etree.ElementTree as ET
from urllib.parse import quote

from agentic_policy.metrics import FINAL, SKILL_OF_NODE, skill_starts

from .store import INFRA, INFRA_CODES, as_dict, clean, dicts, num

SKILLS = set(SKILL_OF_NODE.values())


# -- VLM calls

def _pt(p):
    return [float(p[0]), float(p[1])] if isinstance(p, list) and len(p) == 2 and all(num(v) is not None for v in p) else None


def targets(output):
    """Pixels the VLM returned, as shapes to draw: [{label, shape: point|line|polygon, points}]"""
    out = []

    def add(label, shape, pts):
        pts = [_pt(p) for p in pts] if isinstance(pts, list) else []
        if pts and all(pts):
            out.append(dict(label=label, shape=shape, points=pts))

    def walk(d, label):
        if isinstance(d, list):
            for i, x in enumerate(d):
                walk(x, f'{label} {i + 1}' if len(d) > 1 else label)
        elif isinstance(d, dict):
            name = str(d.get('color') or d.get('action') or label)
            if d.get('where') and d['where'] != 'table':
                name += f" ({d['where']})"
            for k, v in d.items():
                if k in ('center', 'target_pixel', 'corner_a', 'corner_b'):
                    add(name if k in ('center', 'target_pixel') else f'{name} {k}', 'point', [v])
                elif k == 'corners':
                    add(name, 'polygon', v)
                elif k == 'edge_pixels':
                    add('grasp edge', 'line', v)
                else:
                    walk(v, k)
    walk(output, '')
    return out


def call_id(run, stem, rec):
    return f"{run.id}:{stem}:{rec['line']}"


def call_view(run, stem, rec, full=False, attempt=None):
    cid = call_id(run, stem, rec)
    d = {k: v for k, v in rec.items() if full or k not in ('system', 'prompt', 'line')}
    link = f"/api/vlm-calls/{quote(cid, safe=':')}"
    has_image = run.image(stem, rec) is not None
    return dict(d, id=cid, line=rec['line'], episode=f'{run.id}:{attempt or stem}', error=str(rec.get('error') or ''),
                targets=targets(rec.get('output')), image_missing=bool(rec.get('image')) and not has_image,
                links=dict(self=link, image=f'{link}/image' if has_image else None))


def episode_calls(run, ep):
    m = INFRA.fullmatch(ep)
    stem = m[1] if m else ep
    return stem, run.attribution(stem).get(ep, [])


# -- behavior tree

def parse_tree(xml):
    """-> (nodes in execution order of the XML, error). SubTrees are expanded in place."""
    if not isinstance(xml, str) or not xml.strip():
        return [], ''
    if '<!DOCTYPE' in xml or '<!ENTITY' in xml:
        return [], 'refused: the XML declares a DOCTYPE'
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as e:
        return [], f'does not parse: {e}'
    trees = {t.get('ID'): t for t in root.iter('BehaviorTree')}
    main = trees.get(root.get('main_tree_to_execute')) if root.get('main_tree_to_execute') else next(iter(trees.values()), None)
    if main is None:
        return [], 'no BehaviorTree element to run'
    nodes = []

    def walk(e, parent, depth, inside):
        tag = e.tag
        attrs = dict(e.attrib)
        if tag in ('Action', 'Condition', 'Control', 'Decorator') and 'ID' in attrs:
            tag = attrs.pop('ID')
        name = attrs.pop('name', None) or (attrs.get('ID') if tag == 'SubTree' else None) or tag
        n = dict(id=len(nodes), parent=parent, depth=depth, node=tag, name=name, attrs=attrs, children=[])
        nodes.append(n)
        if parent is not None:
            nodes[parent]['children'].append(n['id'])
        kids = list(e)
        if tag == 'SubTree':
            sub = attrs.get('ID')
            kids = list(trees[sub]) if sub in trees and sub not in inside and depth < 60 else []
            inside = inside | {sub}
        for k in kids:
            if isinstance(k.tag, str):
                walk(k, n['id'], depth + 1, inside)
    for k in main:
        if isinstance(k.tag, str):
            walk(k, None, 0, frozenset({main.get('ID')}))
    return nodes, ''


def replay(nodes, events):
    """Assign each event to a tree node and fold the states.

    The `uid` in an event (BT.CPP numbers nodes from 1 in XML order) names the node. Automatic steps are not nodes: they carry
    `owner_uid`, see auto_steps(). Older logs have only the node type and name, and unnamed nodes of one type share a name;
    there, candidates are narrowed with the rules of BT.CPP: the state before must match, a node can only start under a
    running parent, in turn, and ends after its children.
    -> (steps [{event, node, from, to}], number of events that stayed ambiguous, events without a node)
    """
    state = ['IDLE'] * len(nodes)
    steps, ambiguous, unknown = [], 0, 0
    by_name = {}
    for n in nodes:
        by_name.setdefault((n['node'], n['name']), []).append(n['id'])
        n.update(result='', state='IDLE', successes=0, failures=0, failure_code='', halts=0)

    def plausible(i, e):
        n = nodes[i]
        score = 4 * (state[i] == e.get('from'))
        if e.get('from') == 'RUNNING':  # children end, or are halted, before their parent
            score += 2 * all(state[c] != 'RUNNING' for c in n['children'])
        p = n['parent']
        if p is None:
            return score
        if e.get('to') == 'IDLE':  # a parent resets its children together, once none of them runs
            return score + all(state[c] != 'RUNNING' for c in nodes[p]['children'])
        score += 2 * (state[p] == 'RUNNING')
        before = nodes[p]['children'][:nodes[p]['children'].index(i)]
        kind = nodes[p]['node']
        want = ('SUCCESS', 'SKIPPED') if 'Sequence' in kind else ('FAILURE', 'SKIPPED') if kind in ('Fallback', 'ReactiveFallback') else None
        if want:
            score += all(state[b] in want or 'Reactive' in kind and state[b] == 'IDLE' for b in before)
        return score
    for k, e in enumerate(events):
        if e.get('node') == '_run' or e.get('auto') or not e.get('to'):
            continue
        uid = e.get('uid')
        if isinstance(uid, int) and 1 <= uid <= len(nodes) and nodes[uid - 1]['node'] == e.get('node'):
            i = uid - 1
        else:
            cand = by_name.get((e.get('node'), e.get('name'))) or []
            if not cand:
                unknown += 1
                continue
            scores = [plausible(i, e) for i in cand]
            best = [i for i, s in zip(cand, scores) if s == max(scores)]
            ambiguous += len(best) > 1
            i = best[0]
        n, to = nodes[i], str(e['to'])
        state[i] = n['state'] = to
        if to in FINAL:
            n['result'] = to
            n['successes' if to == 'SUCCESS' else 'failures'] += 1
            if to == 'FAILURE' and e.get('failure_code'):
                n['failure_code'] = str(e['failure_code'])
        elif to == 'IDLE' and e.get('from') == 'RUNNING':
            n['result'], n['halts'] = 'HALTED', n['halts'] + 1
        steps.append(dict(event=k, node=i, **{'from': e.get('from'), 'to': to}, failure_code=str(e.get('failure_code') or '')))
    return steps, ambiguous, unknown


def auto_steps(nodes, events):
    """Home and put-back moves the executor added by itself, with the tree node that needed them (owner_uid)."""
    out = []
    for k, e in enumerate(events):
        uid = e.get('owner_uid')
        if e.get('auto') and e.get('to') and isinstance(uid, int) and 1 <= uid <= len(nodes):
            out.append(dict(event=k, owner=uid - 1, node=str(e.get('node') or ''), name=str(e.get('name') or ''), to=str(e['to']),
                            **{'from': e.get('from')}, failure_code=str(e.get('failure_code') or '')))
    return out


def tree_view(run, ep, calls, d, live_events=None):
    details = as_dict(d.get('details'))
    xml, source = details.get('tree_xml'), 'the tree that was run'
    if not xml:
        plans = [as_dict(c.get('output')).get('tree_xml') for c in calls if c.get('purpose') == 'plan']
        xml = next((p for p in reversed(plans) if p), None)
        source = 'the last tree the VLM proposed (no result was logged for it)'
    if not xml and not d and live_events is not None and ep.endswith('vlm_bt'):
        xml, source = active_tree(run), 'the active tree in the library'
    nodes, error = parse_tree(xml)
    events = events_of(details) or live_events or []
    steps, ambiguous, unknown = replay(nodes, events)
    return dict(source=source if xml else '', xml=xml, error=error, nodes=nodes, steps=steps, auto_steps=auto_steps(nodes, events), ambiguous_events=ambiguous,
                unmatched_events=unknown, executed=bool(steps), environment=details.get('env_id'),
                new_environment=details.get('new_environment'), why=details.get('why') or '',
                plan_tries=dicts(details.get('plan_tries')), segments=dicts(details.get('segments')),
                recordings_before=as_dict(details.get('recordings_before')), recordings_after=as_dict(details.get('recordings_after')))


def active_tree(run):
    lib = as_dict(run._json(run.path / 'library' / 'library.json')[0])
    env = lib.get('active')
    if not isinstance(env, str) or env not in as_dict(lib.get('envs')):
        return None
    f = run.inside(run.path / 'library' / 'envs' / env / 'tree.xml')
    return f.read_text(errors='replace') if f else None


def run_summary(events):
    """The executor's closing entry (node "_run"): message, looks, done and failed cubes, validation errors."""
    e = next((e for e in reversed(events) if e.get('node') == '_run' and e.get('name') != 'events_truncated'), None)
    if e is None:
        return None
    code = str(e.get('failure_code') or '')
    return dict({k: v for k, v in e.items() if k not in ('node', 'name', 'from', 'to')}, failure_code=code, infrastructure=code in INFRA_CODES,
                success=e.get('success', e.get('to') == 'SUCCESS'), message=str(e.get('message') or ''),
                **{k: [str(x) for x in e[k]] if isinstance(e.get(k), list) else [] for k in ('done', 'failed', 'errors')})


def events_of(details):
    """Logged tree events; entries whose names are not text are dropped."""
    return [e for e in dicts(details.get('events')) if all(isinstance(e.get(k), (str, type(None))) for k in ('node', 'name', 'from', 'to', 'skill'))]


# -- timeline

def _vlm_items(run, stem, calls, details):
    looks, tries, out = dicts(details.get('looks')), dicts(details.get('plan_tries')), []
    for c in calls:
        t, w = num(c.get('t')), num(c.get('wall_s'))
        ok = not c.get('error')
        item = dict(kind='vlm', label=str(c.get('purpose') or 'call'), status='ok' if ok else 'error', call=c['line'],
                    call_id=call_id(run, stem, c), message=str(c.get('error') or ''), start=t,
                    end=t + w if t is not None and w is not None else None, wall_s=w, attempt=c.get('attempt'),
                    tokens_in=num(c.get('tokens_in')), tokens_out=num(c.get('tokens_out')),
                    time_source='logged' if t is not None else 'unknown')
        if ok and c.get('purpose') == 'locate' and looks:
            item['look'] = looks.pop(0)
        if ok and c.get('purpose') == 'plan' and tries:
            errors = tries.pop(0).get('errors') or []
            item['tree_errors'] = [str(e) for e in errors] if isinstance(errors, list) else [str(errors)]
            if item['tree_errors']:
                item['status'] = 'rejected'
        out.append(item)
    return out


def _event_items(events):
    out, open_, starts = [], {}, skill_starts(events)
    keyed = any('skill' in e for e in events)  # the executor marks every finished skill with a "skill" key, exactly once
    for k, e in enumerate(events):
        if e.get('node') == '_run':
            continue  # shown as the run summary
        node, name, frm, to = e.get('node'), e.get('name'), e.get('from'), e.get('to')
        t = num(e.get('wall'))
        base = dict(event=k, node=str(node or ''), name=str(name or ''), sim_t=num(e.get('t')), time_source='logged' if t is not None else 'unknown')
        skill = e.get('skill') or (None if keyed and to != 'RUNNING' and to != 'IDLE' else SKILL_OF_NODE.get(node))
        halted = frm == 'RUNNING' and to == 'IDLE'
        if to == 'RUNNING':
            open_[(node, name)] = t
        if skill in SKILLS and (to in FINAL or halted) and ('skill' in e or not keyed):
            code = str(e.get('failure_code') or '')
            out.append(dict(base, kind='skill', label=str(skill), status='ok' if to == 'SUCCESS' else 'halted' if halted else 'failed',
                            start=starts.get(k, t), end=t, failure_code=code or ('halted' if halted else ''),
                            message=str(e.get('message') or ''), cube=e.get('cube'), sim_duration=num(e.get('sim_duration')),
                            plan_wall_s=num(e.get('plan_wall_s')), gripper_width=num(e.get('gripper_width')), auto=bool(e.get('auto'))))
        elif skill in SKILLS and not halted:
            continue  # its start is part of the skill item, its reset says nothing new
        else:
            start = open_.pop((node, name), None) if to in FINAL or halted else None
            extra = {x: v for x, v in e.items() if x not in ('node', 'name', 'from', 'to', 't', 'wall', 'failure_code', 'message')}
            out.append(dict(base, kind='node', label=str(name or node), status={'SUCCESS': 'ok', 'FAILURE': 'failed', 'RUNNING': 'started'}.get(
                to, 'halted' if halted else 'reset'), start=t if start is None else start, end=t, to=to, **{'from': frm},
                failure_code=str(e.get('failure_code') or ''), message=str(e.get('message') or ''), data=extra))
    return out


def _wall(r):
    a, b = num(r.get('wall_start')), num(r.get('wall_end'))
    ok = a is not None and b is not None
    return dict(start=a if ok else None, end=b if ok else None, time_source='logged' if ok else 'unknown')


def _step_items(calls, details, vlm_items):
    """vlm_only: join VLM answers, steps and skill results by their order.

    Logs from before skills had wall_start and wall_end give only bounds: the VLM calls before and after."""
    skills = dicts(details.get('skills'))
    steps = dicts(details.get('steps'))
    good = [(c, v) for c, v in zip(calls, vlm_items) if c.get('purpose') == 'step' and not c.get('error')]
    out, si, timed = [], 0, any(num(r.get('wall_start')) is not None for r in skills)
    pos = 0
    for k, (c, v) in enumerate(good):
        after = next((x['start'] for x in vlm_items if x['start'] is not None and v['start'] is not None and x['start'] > v['start']), None)
        actions = dicts(as_dict(c.get('output')).get('actions'))
        for a in actions:
            if pos >= len(steps) or as_dict(steps[pos].get('action')).get('action') != a.get('action'):
                break
            s = steps[pos]
            pos += 1
            item = dict(kind='skill', label=str(a.get('action')), step=num(s.get('i')), action=a, target=s.get('target'), status='ok',
                        failure_code='', message=str(s.get('error') or ''), start=v['end'], end=after,
                        time_source='bounded' if v['end'] is not None and after is not None else 'unknown', call=v['call'], cube=None,
                        sim_duration=None, plan_wall_s=None, gripper_width=None)
            if timed:  # an answer that moves nothing happens when it arrives
                item.update(end=v['end'], time_source='logged' if v['end'] is not None else 'unknown')
            if s.get('error'):
                item.update(status='rejected', failure_code='rejected')
            elif a.get('action') == 'done':
                item.update(label='done', end=v['end'])
            elif si < len(skills):
                r = skills[si]
                si += 1
                if timed:
                    item.update(_wall(r))
                item.update(status='ok' if r.get('success') else 'failed', failure_code=str(r.get('failure_code') or ''),
                            message=str(r.get('message') or ''),
                            **{x: num(r.get(x)) for x in ('sim_duration', 'plan_wall_s', 'gripper_width')})
            if item['start'] is not None and item['end'] is not None and item['end'] < item['start']:
                item['end'] = item['start']
            out.append(item)
            if item['status'] != 'ok':
                break
    # Anything that could not be joined is still shown.
    for s in steps[pos:]:
        out.append(dict(kind='skill', label=str(as_dict(s.get('action')).get('action') or 'step'), step=num(s.get('i')), action=s.get('action'),
                        status='unknown', failure_code='', message=str(s.get('error') or ''), start=None, end=None, time_source='unknown'))
    if not steps:
        for r in skills:
            out.append(dict(kind='skill', label=str(r.get('skill')), status='ok' if r.get('success') else 'failed',
                            failure_code=str(r.get('failure_code') or ''), message=str(r.get('message') or ''), **_wall(r), sim_duration=num(r.get('sim_duration')), plan_wall_s=num(r.get('plan_wall_s'))))
    return out


def build(run, ep, live_events=None):
    """Everything the episode page and the digest need."""
    d = as_dict(run.record(ep)[0])
    details = as_dict(d.get('details'))
    stem, calls = episode_calls(run, ep)
    vlm = _vlm_items(run, stem, calls, details)
    if not details.get('events'):  # broken off or still running: the file written as the events arrived
        live_events = events_of(dict(events=run.logged_events(ep))) or live_events
    events = events_of(details) or live_events or []
    items = vlm + _event_items(events) + ([] if events else _step_items(calls, details, vlm))
    # Items without a time go right after the item they followed in the log.
    timed = [i for i in items if i['start'] is not None]
    untimed = [i for i in items if i['start'] is None]
    # An item is listed when it ended; a step that starts when its call ends must come after that call.
    order = {id(i): n for n, i in enumerate(items)}
    timed.sort(key=lambda i: (i['end'] if i['end'] is not None else i['start'], i['kind'] != 'vlm', order[id(i)]))
    t0, began = min((i['start'] for i in timed), default=None), num(d.get('episode_wall_start'))
    if began is not None and (t0 is None or began <= t0):
        t0, axis = began, 'wall-clock seconds since the episode started'
    else:
        axis = 'wall-clock seconds since the first logged entry'
    ended, frame0 = num(d.get('episode_wall_end')), num(d.get('video_first_frame_sim_t'))
    items = timed + untimed
    for n, i in enumerate(items):
        i['seq'] = n
        if frame0 is not None and i.get('sim_t') is not None and i['sim_t'] >= frame0:
            i['video_s'] = i['sim_t'] - frame0  # where it ended in the video, which plays in simulated time
        i['infrastructure'] = i.get('failure_code') in INFRA_CODES
        s, e = i.pop('start'), i.pop('end')
        i['start_s'] = None if s is None else s - t0
        i['end_s'] = None if s is None else (s if e is None else e) - t0
    tree = tree_view(run, ep, calls, d, live_events)
    seq = {i['event']: i for i in items if 'event' in i}
    for s in tree['steps'] + tree['auto_steps']:
        e = events[s['event']]
        w = num(e.get('wall'))
        s['t_s'] = None if w is None or t0 is None else w - t0
        if s['event'] in seq:
            seq[s['event']]['tree_node'] = s['owner'] if 'owner' in s else s['node']
    notes = []
    if untimed:
        notes.append(f'{len(untimed)} entries have no logged time; they are listed last, in log order.')
    if any(i['time_source'] == 'bounded' for i in items):
        notes.append('Skill times are not logged for vlm_only: a skill is placed between the VLM calls before and after it.')
    if tree['ambiguous_events']:
        notes.append(f"{tree['ambiguous_events']} tree events fit more than one node (nodes without a unique name); the first match was used.")
    if any(e.get('name') == 'events_truncated' for e in events):
        notes.append('The executor stopped storing events at its limit; the tree timeline is incomplete.')
    return clean(dict(t0=t0, axis=axis, end_s=None if ended is None or t0 is None else ended - t0, items=items, run_summary=run_summary(events), tree=tree, notes=notes))
