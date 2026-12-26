"""Recorded segments: one JSON file each, read from disk at every replay."""
import json
import math
import os
import re
import tempfile
import time

NAME = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,99}$')


def path_for(directory, name):
    if not NAME.match(name or ''):
        raise ValueError(f'bad recording name {name!r}')
    return os.path.join(directory, name + '.json')


def save(directory, name, joints, gripper, times, env_signature):
    """Write atomically: readers see the old file or the new one, never half of one."""
    path = path_for(directory, name)
    os.makedirs(directory, exist_ok=True)
    data = {
        'name': name,
        'joints': [[round(v, 6) for v in q] for q in joints],
        'gripper': [round(v, 5) for v in gripper],
        'times': [round(t, 4) for t in times],
        'created': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
        'env_signature': env_signature,
    }
    fd, tmp = tempfile.mkstemp(dir=directory, prefix=f'.{name}.', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w') as f:
            json.dump(data, f)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp, 0o644)
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise
    return path


def load(directory, name, limits, max_speeds):
    """Read and check a recording. Raises FileNotFoundError or ValueError."""
    with open(path_for(directory, name)) as f:
        d = json.load(f)
    try:
        joints, gripper, times = d['joints'], d['gripper'], d['times']
        ok = len(joints) == len(gripper) == len(times) >= 2 and all(len(q) == 6 for q in joints)
        numbers = [v for q in joints for v in q] + gripper + times
        ok = ok and all(isinstance(v, (int, float)) and math.isfinite(v) for v in numbers)
    except (KeyError, TypeError) as e:
        raise ValueError(f'recording is malformed: {e!r}') from e
    if not ok:
        raise ValueError('recording is malformed')
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('recording times do not increase')
    for q in joints:
        if any(not lo - 1e-3 <= v <= hi + 1e-3 for v, (lo, hi) in zip(q, limits)):
            raise ValueError('recording leaves the joint limits')
    if any(not 0 <= g <= 0.09 for g in gripper):
        raise ValueError('recording leaves the gripper limits')
    for a, b, ta, tb in zip(joints, joints[1:], times, times[1:]):
        if any(abs(y - x) / (tb - ta) > 1.25 * v for x, y, v in zip(a, b, max_speeds)):
            raise ValueError('recording is faster than the speed limits')
    return d
