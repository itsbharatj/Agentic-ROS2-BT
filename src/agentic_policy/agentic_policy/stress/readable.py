"""A tree in plain English. Made by code from the XML that will run, not by the VLM, so the text cannot say something else than the tree."""
from .checker import check, load

BLOCK = {
    'Sequence': 'Do in order; stop at the first step that fails, and count this block as failed:',
    'Fallback': 'Try in order until one works:',
    'ReactiveSequence': 'Keep checking the conditions first; if one stops being true, cancel what follows. Do in order:',
    'ReactiveFallback': 'Keep checking the earlier options; try in order until one works:',
    'SequenceWithMemory': 'Do in order; when tried again, go on at the step that failed:',
    'Inverter': 'True if the following fails, and the other way round:',
    'ForceSuccess': 'Do this, and go on even if it fails:',
    'ForceFailure': 'Do this, then count it as failed in any case (this makes a loop around it go round again):',
    'KeepRunningUntilFailure': 'Repeat until a step fails (then this block counts as failed):',
    'PauseUnlessClear': 'GUARD: whenever the intrusion sensor is active, the arm stops at once, keeps what it holds, and goes on when the area is clear. Under this guard:',
    'RunOnce': 'Only the first time:', 'IfThenElse': 'If the first is true do the second, otherwise the third:',
    'WhileDoElse': 'While the first is true do the second, otherwise the third:', 'Parallel': 'At the same time:', 'ParallelAll': 'At the same time:'}
BLOCK['AsyncSequence'], BLOCK['AsyncFallback'] = BLOCK['Sequence'], BLOCK['Fallback']


def times(n, what):
    return f'without any limit{what}' if n.strip() == '-1' else f'at most {n} times{what}'


def var(n, port):
    v = n.attr.get(port, '')
    return v[1:-1].replace('_', ' ') if v.startswith('{') else v


def leaf(n):
    a, only = n.get, n.attr.get('only', '')
    who = f"one of {', '.join(s.strip() for s in only.split(';') if s.strip())}" if only else 'any cube'
    return {
        'Home': 'Move the arm home and open the hand.',
        'LocateObjects': 'LOOK: take a picture and measure the cubes on the table and the boxes.',
        'HasNextCube': f'Is there still a cube from the last look to do ({who})?',
        'NextCube': f"Take the next cube from the last look ({who}) as \"{var(n, 'cube')}\".",
        'Approach': f"Go above \"{var(n, 'target')}\" with the hand open.",
        'Grasp': f"Go down to \"{var(n, 'target')}\" and close the hand.",
        'Carry': 'Lift the cube and bring it to the fixed carry pose.',
        'BoxPose': f"Use the place where the last look saw {n.attr.get('box')} as \"{var(n, 'pose')}\".",
        'PlaceAt': f"LET GO over \"{var(n, 'target')}\"" + (f", from {n.attr['release_height']} m" if 'release_height' in n.attr else '') +
                   (f", and record the motion as \"{n.attr['record_as']}\"" if n.attr.get('record_as') else '') + '.',
        'ReplaySegment': f"LET GO by repeating the recorded motion \"{a('recording')}\" (fails if there is none).",
        'MoveVia': f"Move the hand in a straight line to x={n.attr.get('x')}, y={n.attr.get('y')}, height {n.attr.get('height', '0.15')} m, keeping what it holds.",
        'AreaClear': 'Is the area clear of people?', 'MarkDone': 'Note the cube as done.', 'RecordFailure': 'Note the cube as failed and leave it for the next look.',
        'AlwaysSuccess': 'Do nothing (counts as success).', 'AlwaysFailure': 'Count this as failed.', 'Sleep': f"Wait {n.attr.get('msec')} ms.",
    }.get(n.tag, f'{n.tag} {n.attr}')


def lines(n, number=(), depth=0):
    pad = '  ' * depth + (f'{number[-1]}. ' if number else '')
    if not n.kids:
        return [pad + leaf(n)]
    if n.tag == 'SubTree':
        return lines(n.kids[0], number, depth)
    name = n.attr.get('name')
    title = f'[{name}] ' if name else ''
    if n.tag == 'RetryUntilSuccessful':
        text = f"Repeat until it works, {times(n.attr.get('num_attempts', '1'), '')}:"
    elif n.tag == 'Repeat':
        text = f"Repeat {times(n.attr.get('num_cycles', '1'), ', stop if it fails')}:"
    elif n.tag == 'Timeout':
        text = f"Give up after {n.attr.get('msec')} ms:"
    elif n.tag == 'Delay':
        text = f"Wait {n.attr.get('delay_msec')} ms, then:"
    else:
        text = BLOCK.get(n.tag, n.tag + ':')
    out = [pad + title + text]
    for i, k in enumerate(n.kids, 1):
        out += lines(k, (*number, i), depth + 1)
    return out


UNKNOWN = '''What this text cannot tell you
- How many cubes there are, where they are, and in which order they are taken: that comes from each look, and a look can be wrong.
- Which branch is taken, and how often a block repeats. Only the limits are fixed.
- The path of a move. It is planned when it is needed, or repeated from a recording.
- The system adds three things by itself: it goes home before a look; it puts a held cube back where it was picked before the hand opens; it stops
  the run when limits are reached. It reports success only if the last look found an empty table.'''


def render(xml, task):
    """The page a person reads before approving."""
    r = check(xml, task)
    found = [f"- {f['rule'].upper()}: {f['message']}" + (f" (at {f['where']})" if f['where'] else '') + f"  [seen when: {f['scenario']}]" for f in r['findings']]
    if r['unsupported']:
        found.append(f"- NOT FULLY CHECKED: {r['unsupported']}")
    return '\n'.join(['TASK', task.instruction, '', 'THE PLAN', *lines(load(xml)), '', f"AUTOMATIC CHECK ({r['runs']} runs on paper)",
                      *(found or ['- no violation of the stated rules found; this is not a proof']), '', UNKNOWN])
