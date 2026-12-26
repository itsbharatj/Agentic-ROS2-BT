"""One HTML file with the same views as the server: the API answers are embedded, images shrunk, nothing is loaded from elsewhere."""
import base64
import json
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

from . import timeline
from .api import STATIC, Api, shrink
from .store import INFRA, Store, clean

TIERS = ((720, 72), (560, 62), (400, 55), (280, 45))  # width, JPEG quality: the first one that fits is used
MB = 1000 * 1000


def script_json(x):
    """JSON that cannot end its <script> element, whatever the logs contain."""
    s = json.dumps(clean(x), ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode('utf-8', 'replace').decode()
    return s.replace('<', '\\u003c').replace('\u2028', '\\u2028').replace('\u2029', '\\u2029')


def b64(data):
    return base64.b64encode(data).decode()


def small_video(path):
    """Re-encoded smaller with ffmpeg, or None."""
    if not shutil.which('ffmpeg'):
        return None
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / 'v.mp4'
        try:
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-threads', '2', '-i', str(path), '-vf', 'scale=480:-2,fps=5', '-an', '-c:v', 'libx264',
                            '-preset', 'veryfast', '-crf', '32', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(out)],
                           check=True, timeout=600, stdin=subprocess.DEVNULL, capture_output=True)
            return out.read_bytes()
        except (subprocess.SubprocessError, OSError):
            return None


def export(run_dir, out, max_mb=15, videos=True):
    store = Store(Path(run_dir).resolve())
    run = store.runs()[0]
    api, limit = Api(store), max_mb * MB
    data, texts, left_out, images, strings, index = {}, {}, [], [], [], {}

    def grab(path):
        status, ctype, body = api.get(path)
        if status != 200:
            return
        try:
            if ctype.startswith('application/json'):
                data[path] = json.loads(body)
                return
        except ValueError:
            pass  # a broken result file is shown as it is
        texts[path] = body.decode('utf-8', 'replace')

    def intern(s):
        """Prompts repeat from call to call; keep each once."""
        if s not in index:
            index[s] = len(strings)
            strings.append(s)
        return {'$s': index[s]}
    o = run.overview()
    for p in ('/api/runs', o['links']['self'], o['links']['digest'], o['links']['compare'], o['links']['compare_md']):
        grab(p)
    eps = run.summaries()
    data['/api/episodes'] = dict(total=len(eps), items=eps)
    raws = []
    for s in eps:
        for k in ('self', 'digest'):
            grab(s['links'][k])
        stem, calls = timeline.episode_calls(run, s['episode'])
        views = []
        for c in calls:
            v = timeline.call_view(run, stem, c, True, s['episode'])
            for k in ('system', 'prompt'):
                if isinstance(v.get(k), str) and len(v[k]) > 200:
                    v[k] = intern(v[k])
            views.append(v)
            if v['links']['image']:
                images.append((v['links']['image'], run.image(stem, c)))
        data[s['links']['vlm_calls']] = dict(total=len(views), items=views)
        name = s['episode'] if INFRA.fullmatch(s['episode']) else f"{s['episode']}.json"
        f = run.inside(run.path / 'episodes' / name)
        if f:
            raws.append((s['links']['raw'], f))

    def page(media):
        info = dict(made=time.time(), run=run.id, left_out=left_out, max_mb=max_mb)
        store_js = dict(info=info, data=data, texts=texts, strings=strings, media=media)
        html = (STATIC / 'index.html').read_text()
        css, js = (STATIC / 'style.css').read_text(), (STATIC / 'app.js').read_text()
        policy = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:; media-src data: blob:")
        return (html.replace('<!--csp-->', f'<meta http-equiv="Content-Security-Policy" content="{policy}">')
                .replace('<link rel="stylesheet" href="style.css">', f'<style>\n{css}</style>')
                .replace('<script src="app.js" defer></script>',
                         f'<script type="application/json" id="export-data">{script_json(store_js)}</script>\n<script>\n{js}</script>'))
    # Raw result files next to the parsed ones, as long as they stay a minor part.
    room = limit * 0.2
    for link, f in raws:
        size = f.stat().st_size
        if size <= room:
            grab(link)
            room -= size
        else:
            left_out.append(f'raw JSON of {f.name} ({size / MB:.1f} MB)')
    base = len(page({}).encode()) + 20000  # room for the notes
    if base > limit:
        raise SystemExit(f'the logs alone need {base / MB:.1f} MB; raise --max-mb')
    media, width = {}, 0
    for n, (w, q) in enumerate(TIERS):
        room, media, cache = limit - base, {}, {}
        for link, f in images:
            if f not in cache:
                got = shrink(f, w, q)
                cache[f] = got and dict(src=f'data:image/jpeg;base64,{b64(got[0])}', w=got[1], h=got[2])
            if cache[f]:
                media[link] = cache[f]
                room -= len(cache[f]['src']) + len(link) + 60
            if room < 0:
                break
        width = w
        if room >= 0:
            break
        if n == len(TIERS) - 1:  # even the smallest size is too much: spread what fits over the whole run
            fits = max(1, int(len(images) * (limit - base) / sum(len(m['src']) + 200 for m in media.values()) * len(media) / len(images) * 0.95))
            step = len(images) / fits
            chosen = {images[int(k * step)][0] for k in range(fits)}
            media, room = {}, limit - base
            for link, f in images:
                got = shrink(f, w, q) if link in chosen else None
                if got and room > len(got[0]) * 1.4 + 200:
                    media[link] = dict(src=f'data:image/jpeg;base64,{b64(got[0])}', w=got[1], h=got[2])
                    room -= len(media[link]['src']) + len(link) + 60
            left_out.append(f'{len(images) - len(media)} of {len(images)} VLM images (size limit)')
    n_images, n_videos = len(media), 0
    for s in eps:
        f = run.video(s['episode'])
        if not f:
            continue
        small = small_video(f) if videos else None
        if small and len(small) * 4 / 3 + 200 < room:
            media[s['links']['video']] = dict(src=f'data:video/mp4;base64,{b64(small)}')
            room -= len(media[s['links']['video']]['src']) + 100
            n_videos += 1
        else:
            left_out.append(f"video of {s['episode']}" + ('' if not videos else ' (size limit)' if small else ' (could not be re-encoded)'))
    html = page(media)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html)
    return dict(bytes=len(html.encode()), episodes=len(eps), images=n_images, image_width=width, videos=n_videos, left_out=left_out)
