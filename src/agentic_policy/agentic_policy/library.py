"""Stored plans and recordings, one entry per environment (box pose + unexpected objects).

<root>/library.json          index
<root>/envs/<id>/tree.xml    tree written by the VLM
<root>/envs/<id>/recordings/ this environment's recordings while another environment is active

The skill server only knows recordings_dir. Switching environment moves its files out and the new environment's in,
so a recording made for one box position can never be replayed for another.
"""
import hashlib
import json
import math
import shutil
import time
from pathlib import Path

from .geometry import wrap90

BOX_TOL_M = 0.015
BOX_TOL_DEG = 10.0
MAX_CONSECUTIVE_FAILURES = 2


def signature(box, unexpected=()):
    """box = {"x","y","yaw"} as measured by the VLM."""
    return dict(box=[round(box['x'], 4), round(box['y'], 4), round(box['yaw'], 4)], unexpected=len(unexpected))


def difference(a, b):
    """'' if the same environment, else the reason it is not."""
    d = math.dist(a['box'][:2], b['box'][:2])
    if d > BOX_TOL_M:
        return f'box moved {1000 * d:.0f} mm'
    dyaw = abs(math.degrees(wrap90(a['box'][2] - b['box'][2])))
    if dyaw > BOX_TOL_DEG:
        return f'box turned {dyaw:.0f} deg'
    if a['unexpected'] != b['unexpected']:
        return f"unexpected objects changed from {a['unexpected']} to {b['unexpected']}"
    return ''


class Library:
    def __init__(self, root, recordings_dir):
        self.root, self.rec_dir = Path(root), Path(recordings_dir)
        self.root.mkdir(parents=True, exist_ok=True)
        self.rec_dir.mkdir(parents=True, exist_ok=True)
        self.index = self.root / 'library.json'
        self.data = json.loads(self.index.read_text()) if self.index.exists() else dict(active=None, next=1, envs={})

    def _save(self):
        tmp = self.index.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.data, indent=1))
        tmp.replace(self.index)

    def _parked(self, env_id):
        d = self.root / 'envs' / env_id / 'recordings'
        d.mkdir(parents=True, exist_ok=True)
        return d

    @property
    def active(self):
        return self.data['active']

    def env(self, env_id):
        return self.data['envs'][env_id]

    def tree(self, env_id):
        return (self.root / 'envs' / env_id / 'tree.xml').read_text()

    def find(self, sig):
        """Closest usable stored environment, or None."""
        ok = [(math.dist(e['signature']['box'][:2], sig['box'][:2]), i) for i, e in self.data['envs'].items()
              if not e['retired'] and not difference(e['signature'], sig)]
        return min(ok)[1] if ok else None

    def why_not_active(self, sig):
        return difference(self.env(self.active)['signature'], sig) if self.active else 'no environment stored yet'

    def add(self, sig, tree_xml, plan):
        env_id = f"env{self.data['next']}"
        self.data['next'] += 1
        self._parked(env_id)
        (self.root / 'envs' / env_id / 'tree.xml').write_text(tree_xml)
        self.data['envs'][env_id] = dict(signature=sig, plan=plan, created=time.time(), runs=0, failures_in_a_row=0,
                                         retired=False, recordings={})
        self._save()
        return env_id

    def activate(self, env_id):
        """Make env_id's recordings (and no others) visible to the skill server."""
        if self.active != env_id or env_id is None:
            out = self._parked(self.active) if self.active else self._parked('_unowned')
            for f in self.rec_dir.glob('*.json'):
                shutil.move(str(f), str(out / f.name))
            if env_id:
                for f in self._parked(env_id).glob('*.json'):
                    shutil.move(str(f), str(self.rec_dir / f.name))
            self.data['active'] = env_id
            self._save()
        return env_id

    def recordings(self):
        """Metadata of the recordings the skill server can currently replay."""
        out = {}
        for f in sorted(self.rec_dir.glob('*.json')):
            raw = f.read_bytes()
            try:
                d = json.loads(raw)
            except ValueError:
                continue  # being written, or broken: the skill server will refuse it
            t = d.get('times') or []
            out[f.stem] = dict(sha=hashlib.sha256(raw).hexdigest()[:12], points=len(t),
                               duration_s=(t[-1] - t[0]) if t else None, created=d.get('created'))
        return out

    def finish_run(self, ok, counts=True):
        """Book-keeping after a run. counts=False: the failure says nothing about the tree (e.g. VLM outage)."""
        if not self.active:
            return
        e = self.env(self.active)
        e['runs'] += 1
        e['recordings'] = self.recordings()
        if ok:
            e['failures_in_a_row'] = 0
        elif counts:
            e['failures_in_a_row'] += 1
            # A tree that never worked is not worth keeping; a proven one gets a second chance.
            if e['runs'] == 1 or e['failures_in_a_row'] >= MAX_CONSECUTIVE_FAILURES:
                e['retired'] = True
                self._save()
                self.activate(None)
                return
        self._save()

    def moved_mid_run(self, sig):
        """The box moved while a tree was running: same tree, new environment, no recordings."""
        old = self.active
        env_id = self.add(sig, self.tree(old), dict(self.env(old)['plan'], copied_from=old))
        self.env(env_id)['runs'] = 1  # the tree itself is already proven to run
        return self.activate(env_id)
