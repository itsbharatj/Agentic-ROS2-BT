"""Video of a vlm_bt episode with the live state of its behavior tree beside the camera view.

    ros2 run agentic_web bt_video runs/exp1 s00_A_vlm_bt out.mp4

Built from the logs and the recorded episode video; nothing is simulated again. Times are simulated time. Waits for the VLM
to write the tree are shortened (--plan-speed) and marked as such on screen.
"""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .timeline import parse_tree, replay

W, H, LEFT = 1600, 900, 800
CROP = 434                              # height of the camera picture above the recorder's own caption
BG, CARD, INK, QUIET, LINE = '#10151c', '#19212b', '#eef2f6', '#93a1b0', '#334050'
COLOR = {'RUNNING': '#3b9dff', 'SUCCESS': '#35c27a', 'FAILURE': '#ff6b5e', 'IDLE': '#56657a', 'SKIPPED': '#56657a'}
SAY = {'Home': 'Moving out of the camera view', 'LocateObjects': 'VLM is looking for cubes', 'Approach': 'Moving above the {c} cube',
       'Grasp': 'Grasping the {c} cube', 'Carry': 'Lifting the {c} cube to the carry pose',
       'ReplaySegment': 'Dropping the {c} cube: replaying the recording', 'PlaceAt': 'Dropping the {c} cube: planning and recording'}


def font(size, bold=False):
    base = '/usr/share/fonts/truetype/dejavu/DejaVuSans'
    return ImageFont.truetype(base + ('-Bold.ttf' if bold else '.ttf'), size)


def fit(d, text, f, width):
    while text and d.textlength(text, font=f) > width:
        text = text[:-2].rstrip() + '…' if not text.endswith('…') else text[:-3].rstrip() + '…'
    return text


def icon(d, x, y, state):
    c = COLOR.get(state, COLOR['IDLE'])
    if state == 'RUNNING':
        d.polygon([(x - 6, y - 8), (x + 8, y), (x - 6, y + 8)], fill='white')
    elif state == 'SUCCESS':
        d.line([(x - 7, y), (x - 2, y + 6), (x + 8, y - 7)], fill=c, width=4)
    elif state == 'FAILURE':
        d.line([(x - 6, y - 6), (x + 6, y + 6)], fill=c, width=4)
        d.line([(x - 6, y + 6), (x + 6, y - 6)], fill=c, width=4)
    else:
        d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=c)


def draw_tree(d, nodes, state, code):
    d.text((LEFT + 28, 20), 'Behavior tree written by the VLM', font=font(23, True), fill=INK)
    x = LEFT + 28
    for s, label in (('RUNNING', 'running'), ('SUCCESS', 'succeeded'), ('FAILURE', 'failed'), ('IDLE', 'not active')):
        if s == 'RUNNING':
            d.rounded_rectangle([x - 2, 57, x + 22, 79], 5, fill=COLOR[s])
        icon(d, x + 10, 68, s)
        d.text((x + 28, 59), label, font=font(15), fill=QUIET)
        x += 48 + int(d.textlength(label, font=font(15)))
    top, row = 96, min(32, (H - 112) // max(len(nodes), 1))
    size = max(11, min(16, row - 12))
    pos = lambda n: (LEFT + 38 + n['depth'] * 25, top + n['id'] * row + row // 2)
    for n in nodes:
        px, py = pos(n)
        for c in n['children']:
            cx, cy = pos(nodes[c])
            d.line([(px, py + 11), (px, cy), (cx - 11, cy)], fill=LINE, width=2)
    for n in nodes:
        px, py = pos(n)
        s = state[n['id']]
        leaf = not n['children']
        if s == 'RUNNING':
            d.rounded_rectangle([px - 14, py - row // 2 + 1, W - 20, py + row // 2 - 1], 6, fill='#1673d1' if leaf else '#1d3d61')
        icon(d, px, py, s)
        ink = 'white' if s == 'RUNNING' else INK if s in ('SUCCESS', 'FAILURE') else QUIET
        f = font(size, leaf)
        label = n['name'] if n['name'] == n['node'] else f"{n['name']}"
        d.text((px + 20, py), label, font=f, fill=ink, anchor='lm')
        end = px + 32 + d.textlength(label, font=f)
        extra = [] if n['name'] == n['node'] else [n['node']]
        if s == 'FAILURE' and code[n['id']]:
            extra = [code[n['id']]]
        extra = fit(d, '  '.join(extra), font(size - 2), W - 28 - end)
        d.text((end, py), extra, font=font(size - 2), fill=COLOR['FAILURE'] if s == 'FAILURE' else '#c5d6e8' if s == 'RUNNING' else QUIET, anchor='lm')


def draw_status(d, title, headline, t, facts, note):
    y = CROP * LEFT // 640 + 18
    d.text((24, y), fit(d, headline, font(26, True), LEFT - 48), font=font(26, True), fill=INK)
    d.text((24, y + 40), note, font=font(16), fill='#ffc04d')
    w = (LEFT - 48 - 3 * 12) // 4
    for i, (label, value) in enumerate(facts):
        x = 24 + i * (w + 12)
        d.rounded_rectangle([x, y + 74, x + w, y + 164], 8, fill=CARD)
        d.text((x + 14, y + 86), label, font=font(14), fill=QUIET)
        d.text((x + 14, y + 114), value, font=font(23, True), fill=INK)
    d.text((24, H - 78), title, font=font(15), fill=QUIET)
    d.text((24, H - 50), f'Simulated time {t:.1f} s', font=font(15), fill=QUIET)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('episode')
    ap.add_argument('out', type=Path)
    ap.add_argument('--plan-speed', type=int, default=4, help='speed-up of the wait before the tree starts')
    a = ap.parse_args()
    ep = json.loads((a.run_dir / 'episodes' / f'{a.episode}.json').read_text())
    det = ep['details']
    if not det.get('tree_xml') or ep.get('video_first_frame_sim_t') is None:
        ap.error('needs a vlm_bt episode that was run with --video')
    events = det['events']
    nodes, err = parse_tree(det['tree_xml'])
    if err:
        ap.error(err)
    steps, ambiguous, unknown = replay(nodes, events)
    if ambiguous or unknown:
        print(f'warning: {ambiguous} ambiguous and {unknown} unmatched events')
    t0, fps, n_frames = ep['video_first_frame_sim_t'], ep['video_fps'], ep['video_frames']
    # VLM calls are logged in wall time; map them to simulated time through the logged pairs
    pairs = sorted({(ep['video_first_frame_wall'], t0)} | {(e['wall'], e['t']) for e in events if 'wall' in e})
    calls = [json.loads(x) for x in (a.run_dir / 'vlm' / a.episode / 'calls.jsonl').read_text().splitlines()]
    calls = [c for c in calls if c.get('attempt_id') == ep.get('attempt_id')]
    ends = sorted(np.interp([c['t'] + c['wall_s'] for c in calls], *zip(*pairs)))
    begin = events[0]['t']

    src = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-threads', '1', '-i', str(a.run_dir / 'videos' / f'{a.episode}.mp4'),
                            '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    dst = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(fps),
                            '-i', '-', '-threads', '1', '-vcodec', 'libx264', '-preset', 'veryfast', '-crf', '21', '-pix_fmt', 'yuv420p',
                            '-movflags', '+faststart', str(a.out)], stdin=subprocess.PIPE)
    state, code = ['IDLE'] * len(nodes), [''] * len(nodes)
    k, cube, boxed, drops = 0, '', 0, [0, 0]
    total = ep['cubes_total']
    title = f"{a.episode}, {ep['model']}"
    for i in range(n_frames + 3 * fps):     # hold the last picture for 3 s
        if i < n_frames:
            raw = src.stdout.read(640 * 480 * 3)
            if len(raw) < 640 * 480 * 3:
                break
            frame = Image.frombuffer('RGB', (640, 480), raw)
        t = t0 + min(i, n_frames - 1) / fps
        if i >= n_frames:
            t = events[-1]['t']
        while k < len(steps) and events[steps[k]['event']]['t'] <= t + 1e-6:
            s = steps[k]
            e = events[s['event']]
            if s['to'] != 'IDLE' or e['t'] < events[-1]['t'] - 0.02:   # the reset at the very end would hide the result
                state[s['node']], code[s['node']] = s['to'], s['failure_code']
            if e.get('cube'):
                cube = e['cube'].replace('cube_', '')
            if s['to'] == 'SUCCESS':
                boxed += e['node'] == 'MarkDone'
                drops[0] += e['node'] == 'PlaceAt'
                drops[1] += e['node'] == 'ReplaySegment'
            k += 1
        waiting = t < begin
        if waiting and i % a.plan_speed:
            continue
        img = Image.new('RGB', (W, H), BG)
        img.paste(frame.crop((0, 0, 640, CROP)).resize((LEFT, CROP * LEFT // 640), Image.LANCZOS), (0, 0))
        d = ImageDraw.Draw(img)
        run = [n for n in nodes if state[n['id']] == 'RUNNING' and not n['children']]
        if waiting:
            head = 'VLM is looking at the scene' if t < ends[0] else 'VLM is writing the behavior tree'
        elif run:
            head = SAY.get(run[-1]['node'], run[-1]['name']).format(c=cube)
        elif i >= n_frames - 1:
            head = f"Finished: {ep['cubes_in_box']} of {total} cubes in the box"
        else:
            head = 'Choosing the next step'
        note = f'Sped up {a.plan_speed}x while waiting for the VLM' if waiting and a.plan_speed > 1 else ''
        facts = [('Placed by tree', f'{boxed} of {total}'), ('VLM calls done', str(sum(x <= t + 1e-6 for x in ends))),
                 ('Drops planned', str(drops[0])), ('Drops replayed', str(drops[1]))]
        draw_status(d, title, head, t - t0, facts, note)
        if waiting:
            d.text((LEFT + 28, 20), 'Behavior tree', font=font(23, True), fill=INK)
            d.text((LEFT + 28, 62), 'Not written yet' if det['new_environment'] else 'Loading the stored tree', font=font(18), fill=QUIET)
        else:
            draw_tree(d, nodes, state, code)
        dst.stdin.write(img.tobytes())
    src.stdout.close()
    src.wait()
    dst.stdin.close()
    if dst.wait():
        raise SystemExit('ffmpeg failed')
    print(a.out)


if __name__ == '__main__':
    main()
