"""How far did vlm_skills_plan depart from the plan it announced?"""
from difflib import SequenceMatcher


def executed(details):
    """[(action, object, step number, failed or changed picture)]"""
    out, k = [], 0
    for s in details['steps']:
        a = s['action']
        obj = a.get('cube') if a['action'] in ('approach', 'grasp') else a.get('box') if a['action'] == 'place_at' else a.get('recording') if a['action'] == 'replay' else None
        trouble = bool(s['error'])
        if a['action'] != 'done' and not s['error'] and k < len(details['skills']):
            trouble = not details['skills'][k]['success'] or a['action'] == 'look'
            k += 1
        out.append((a['action'], obj, s['i'], trouble))
    return out


def adherence(details, window=1):
    """Aligns announced and executed steps. Objects count for approach and grasp; box names and recordings are not compared, because
    a planned place that is replayed instead is the same step for a reader. A departure is prompted if one of the `window` steps before it failed or was a look."""
    plan = details.get('announced')
    if not plan:
        return None
    done = executed(details)

    def key(action, obj):
        return ('drop' if action in ('place_at', 'replay') else action, obj if action in ('approach', 'grasp') else None)
    p, e = [key(s['action'], s['object']) for s in plan['steps']], [key(a, o) for a, o, _, _ in done]
    deviations = []
    for op, i0, i1, j0, j1 in SequenceMatcher(None, p, e, autojunk=False).get_opcodes():
        if op == 'equal':
            continue
        prompted = any(done[j][3] for j in range(max(0, j0 - window), j0))
        deviations.append(dict(kind={'insert': 'added', 'delete': 'left out', 'replace': 'changed'}[op], planned=[list(x) for x in p[i0:i1]],
                               executed=[list(x) for x in e[j0:j1]], step=done[j0][2] if j0 < len(done) else None, prompted=prompted))
    same = len(e) - sum(len(d['executed']) for d in deviations)
    return dict(planned=len(p), executed=len(e), followed=same, share_followed=same / len(e) if e else None, departures=deviations,
                unprompted=sum(not d['prompted'] for d in deviations), first_departure=deviations[0]['step'] if deviations else None)
