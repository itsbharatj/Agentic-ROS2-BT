"""Episode numbers from raw records. Anything that was not measured is None, never a guess."""


def split_time(skill_results, vlm_totals):
    known = [r for r in skill_results if r.get('sim_duration') is not None and r.get('plan_wall_s') is not None]
    complete = len(known) == len(skill_results)
    motion = sum(r['sim_duration'] for r in known) if complete else None
    plan = sum(r['plan_wall_s'] for r in known) if complete else None
    total = motion + plan + vlm_totals['vlm_wall_s'] if complete else None
    return dict(motion_sim_s=motion, plan_wall_s=plan, total_s=total)


SKILL_OF_NODE = {'Home': 'home', 'Approach': 'approach', 'Grasp': 'grasp', 'Carry': 'carry', 'PlaceAt': 'place_at',
                 'ReplaySegment': 'replay', 'MoveVia': 'move_to'}
FINAL = ('SUCCESS', 'FAILURE')


def skill_starts(events):
    """{index of a skill's closing event: wall time the skill was sent}. Skills run one at a time, so a leaf that first
    waited for an automatic step (put-back, home) starts when that step ended. Missing if the start was not logged."""
    out, open_, last_end = {}, {}, None
    for i, e in enumerate(events):
        key, wall = (e.get('node'), e.get('name')), e.get('wall')
        if e.get('to') == 'RUNNING':
            open_[key] = wall
        elif (e.get('skill') or SKILL_OF_NODE.get(e.get('node'))) in SKILL_OF_NODE.values() and e.get('from') == 'RUNNING':
            t = open_.pop(key, None)
            if t is not None and wall is not None:
                out[i] = t if last_end is None else min(max(t, last_end), wall)
            last_end = wall if wall is not None else last_end
    return out


def skills_from_events(events):
    """One record per skill call that ended. Times stay None if they were not reported (e.g. a halted skill)."""
    out, starts = [], skill_starts(events)
    for i, e in enumerate(events):
        if (e.get('skill') or SKILL_OF_NODE.get(e.get('node'))) not in SKILL_OF_NODE.values():
            continue
        halted = e.get('from') == 'RUNNING' and e.get('to') == 'IDLE'
        if e.get('to') not in FINAL and not halted:
            continue
        code = e.get('failure_code', '')
        refused = e['to'] == 'FAILURE' and e.get('sim_duration') is None and code in ('not_holding', 'no_recording')
        out.append(dict(skill=e.get('skill') or SKILL_OF_NODE[e['node']], success=e['to'] == 'SUCCESS',
                        cube=e.get('cube'), failure_code='halted' if halted else code, auto=bool(e.get('auto')),
                        sim_duration=0.0 if refused else e.get('sim_duration'),  # refused: the arm was never asked to move
                        plan_wall_s=0.0 if refused else e.get('plan_wall_s'), t=e.get('t'),
                        wall_start=starts.get(i), wall_end=None if refused else e.get('wall')))
    return out


def drops(skill_results):
    """The drop segment, planned (place_at) versus replayed."""
    mode = {'place_at': 'planned', 'replay': 'replayed'}
    return [dict(mode=mode[r['skill']], success=r['success'], failure_code=r['failure_code'],
                 motion_sim_s=r['sim_duration'], plan_wall_s=r['plan_wall_s'])
            for r in skill_results if r['skill'] in mode and not r.get('auto')]  # auto = putting a cube back


def failure_codes(skill_results):
    out = {}
    for r in skill_results:
        if not r['success']:
            c = r.get('failure_code') or 'unknown'
            out[c] = out.get(c, 0) + 1
    return out


def by_purpose(calls):
    out = {}
    for c in calls:
        d = out.setdefault(c['purpose'], dict(calls=0, wall_s=0.0, listed_cost_usd=0.0))
        d['calls'] += 1
        d['wall_s'] += c['wall_s']
        d['listed_cost_usd'] += c['listed_cost_usd']
    return out
