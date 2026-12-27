"""Approval before motion. Nothing moves until <dir>/<name>-<n>/decision.json exists and names exactly this tree (or plan).

  python -m agentic_policy.stress.gate RUN_DIR             shows what is waiting and asks: approve or reject
  python -m agentic_policy.stress.gate --tree FILE --task sort     only shows a tree
"""
import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

from .readable import render
from .tasks import TASKS


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()


class Gate:
    """Called with a tree (XML text) or an announced plan. -> '' if approved, else the reason for the rejection."""

    def __init__(self, root, name, task, status=lambda _t: None, poll_s=0.5, timeout_s=None):
        self.root, self.name, self.task, self.status, self.poll_s, self.timeout_s = Path(root), name, task, status, poll_s, timeout_s
        self.waited = 0.0

    def __call__(self, what):
        if isinstance(what, str):
            subject, page = what, render(what, self.task)
        else:
            subject = json.dumps(what.model_dump(), sort_keys=True)
            page = '\n'.join(['TASK', self.task.instruction, '', 'THE PLAN, in the words of the model. Nothing forces it to act like this.', what.text, '',
                              'If something fails: ' + what.if_something_fails, '', 'Steps: ' + ', '.join(f"{s.action} {s.object or ''}".strip() for s in what.steps)])
        n = 1
        while (self.root / f'{self.name}-{n}').exists():
            n += 1
        d = self.root / f'{self.name}-{n}'
        d.mkdir(parents=True)
        (d / 'subject.txt').write_text(subject)
        (d / 'page.txt').write_text(page)
        (d / 'request.json').write_text(json.dumps(dict(sha256=digest(subject), asked=time.time())))  # last: complete now
        self.status(f'waiting for approval: {d.name}')
        t0 = time.monotonic()
        try:
            while True:
                got = read(d / 'decision.json')
                if got is not None:
                    if got.get('sha256') != digest(subject):
                        return 'the decision was made for another tree or plan'
                    return '' if got.get('decision') == 'approve' else str(got.get('reason') or 'no reason given')
                if self.timeout_s is not None and time.monotonic() - t0 > self.timeout_s:
                    return 'nobody answered in time'
                time.sleep(self.poll_s)
        finally:
            self.waited += time.monotonic() - t0


def read(path):
    try:
        d = json.loads(path.read_text())
        return d if isinstance(d, dict) else None
    except (OSError, ValueError):
        return None


def decide(d, decision, reason=''):
    tmp = d / 'decision.tmp'
    tmp.write_text(json.dumps(dict(decision=decision, reason=reason, sha256=digest((d / 'subject.txt').read_text()), decided=time.time()), indent=1))
    tmp.replace(d / 'decision.json')


def waiting(root):
    return [d for d in sorted(Path(root).glob('*')) if (d / 'request.json').exists() and not (d / 'decision.json').exists()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir', type=Path, nargs='?')
    ap.add_argument('--tree', type=Path)
    ap.add_argument('--task', choices=TASKS, default='sort')
    ap.add_argument('--approve', action='store_true', help='answer the oldest request without asking')
    ap.add_argument('--reject', metavar='REASON')
    a = ap.parse_args()
    if a.tree:
        print(render(a.tree.read_text(), TASKS[a.task]))
        return 0
    if not a.run_dir:
        ap.error('give a run directory or --tree')
    todo = waiting(a.run_dir / 'approvals')
    if not todo:
        print('nothing is waiting for approval')
        return 1
    d = todo[0]
    print((d / 'page.txt').read_text(), f'\n\n{d.name}: the arm does not move until you answer.')
    if a.approve or a.reject:
        decide(d, 'approve' if a.approve else 'reject', a.reject or '')
    else:
        got = input('Approve? Type "approve", or a reason to reject: ').strip()
        if not got:
            print('no answer given; still waiting')
            return 1
        decide(d, 'approve' if got.lower() == 'approve' else 'reject', '' if got.lower() == 'approve' else got)
    print('recorded')
    return 0


if __name__ == '__main__':
    sys.exit(main())
