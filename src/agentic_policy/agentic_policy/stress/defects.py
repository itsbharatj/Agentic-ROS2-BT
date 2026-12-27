"""How good is the checker? Caught, missed and false alarms on trees the VLM wrote and on trees with seeded defects.

  ros2 run agentic_policy checker_study RUN_DIR                 mechanical defects in the trees of a finished run; no VLM calls
  ros2 run agentic_policy checker_study RUN_DIR --vlm-defects 12     also asks the VLM for so many defects (real calls; needs bt_executor)

A defect counts as caught only if the checker names the broken rule. Read the explanations in RUN_DIR/checker/ to confirm that a
defect is one, and every finding on an unchanged tree to decide between defect and false alarm.
"""
import argparse
import json
import re
from pathlib import Path

from ..vlm import DEFAULT_MODEL, CallBudget, VLMClient, VLMError
from .checker import check
from .mutate import mutants, vlm_defect
from .tasks import TASKS

RULES = {'sort': ('order', 'release', 'final_look', 'bounded'), 'intrusion': ('guard', 'final_look', 'bounded', 'release'),
         'keepout': ('keepout', 'release', 'final_look', 'bounded')}


def verdict(xml, task, rule):
    r = check(xml, task)
    rules = sorted({f['rule'] for f in r['findings']})
    return dict(rule=rule, caught=rule in rules, found=rules, unsupported=r['unsupported'])


def trees(run_dir):
    for f in sorted((run_dir / 'episodes').glob('*_vlm_bt.json')):
        d = json.loads(f.read_text())
        if d['details'].get('tree_xml') and not d['details'].get('given_tree'):
            yield f.stem, TASKS[d['scene']['task']], d['details']['tree_xml']


def study(run_dir, vlm=None, n=0, nodes='', validate=None):
    out, base = dict(unchanged=[], mechanical=[], by_vlm=[]), list(trees(run_dir))
    d = run_dir / 'checker'
    d.mkdir(exist_ok=True)
    for name, task, xml in base:
        r = check(xml, task)
        out['unchanged'].append(dict(tree=name, findings=r['findings'], unsupported=r['unsupported']))
        out['mechanical'] += [dict(tree=name, defect=k, **verdict(bad, task, rule)) for k, rule, bad in mutants(xml, task)]
    k = {}
    for i in range(n if base else 0):
        name, task, xml = base[i % len(base)]
        rule = RULES[task.name][k.setdefault(task.name, 0) % 4]
        k[task.name] += 1
        rec = dict(tree=name, rule=rule)
        try:
            got = vlm_defect(vlm, xml, task, rule, nodes)
        except VLMError as e:
            out['by_vlm'].append(dict(rec, error=str(e)))
            continue
        stem = re.sub(r'\W', '_', f'{i:02d}_{name}_{rule}')
        (d / f'{stem}.xml').write_text(got.tree_xml)
        ok, errors = validate(got.tree_xml) if validate else (True, [])
        out['by_vlm'].append(dict(rec, file=stem, valid=ok, errors=errors[:3], explanation=got.explanation, **{a: b for a, b in verdict(got.tree_xml, task, rule).items() if a != 'rule'}))
    (d / 'study.json').write_text(json.dumps(out, indent=1))
    return out


def text(s):
    clean = [t for t in s['unchanged'] if not t['findings'] and not t['unsupported']]
    lines = [f"Unchanged VLM-written trees: {len(s['unchanged'])}, without findings {len(clean)}"]
    lines += [f"  {t['tree']}: {f['rule']}: {f['message']} [{f['scenario']}]" for t in s['unchanged'] for f in t['findings']]
    lines += [f"  {t['tree']}: not fully checked: {t['unsupported']}" for t in s['unchanged'] if t['unsupported']]
    for key, label in (('mechanical', 'Mechanical defects (by the author of the checker)'), ('by_vlm', 'Defects written by the VLM')):
        x = [i for i in s[key] if i.get('valid', True) and 'caught' in i]
        lines.append(f"{label}: caught {sum(i['caught'] for i in x)} of {len(x)}" + (f", {len(s[key]) - len(x)} unusable" if len(x) < len(s[key]) else ''))
        lines += [f"  missed: {i['tree']} {i.get('defect') or i.get('file')} (rule {i['rule']})" for i in x if not i['caught']]
    return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--vlm-defects', type=int, default=0, metavar='N')
    ap.add_argument('--model', default=DEFAULT_MODEL)
    a = ap.parse_args()
    if not a.vlm_defects:
        print(text(study(a.run_dir)))
        return
    from ..planner import without_example
    from ..ros_io import Ros
    from .cell import StressIO
    vlm = VLMClient(a.run_dir / 'checker' / 'vlm', model=a.model, budget=CallBudget(a.vlm_defects), max_tries=1, timeout_s=240)
    with Ros(StressIO, use_sim_time=False) as io:
        print(text(study(a.run_dir, vlm, a.vlm_defects, without_example(io.describe()), io.validate)))


if __name__ == '__main__':
    main()
