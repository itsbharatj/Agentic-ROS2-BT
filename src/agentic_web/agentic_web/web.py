"""agentic-web: serve the console, or export it as one self-contained HTML file."""
import argparse
import os
import sys
from pathlib import Path

from .store import Store, is_run


def serve(a):
    from .api import Api
    from .ros_bridge import Live
    from .server import LOOPBACK, make_server
    if not a.runs_dir.is_dir():
        print(f'agentic-web: {a.runs_dir} does not exist yet; runs appear once it does', file=sys.stderr)
    live = Live(not a.no_ros)
    server = make_server(Api(Store(a.runs_dir), live), a.host, a.port, a.allow_host)
    print(f'http://{a.host}:{server.server_port}/  runs from {a.runs_dir.resolve()}  live ROS: {live.reason or "on"}', flush=True)
    if a.host not in LOOPBACK:
        print('WARNING: no login and no encryption. Everyone who can reach this address can read all prompts, answers, images and '
              'videos in the runs directory and watch the live camera. They cannot change anything or move the robot.', file=sys.stderr)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        live.close()
    return 0


def export(a):
    from .export import export as run_export
    if not is_run(a.run_dir):
        print(f'agentic-web: {a.run_dir} is not a run directory (no manifest.json and no episodes/)', file=sys.stderr)
        return 2
    r = run_export(a.run_dir, a.out, a.max_mb, not a.no_video)
    print(f"{a.out}: {r['bytes'] / 1e6:.1f} MB, {r['episodes']} episodes, {r['images']} images at {r['image_width']} px, {r['videos']} videos")
    for n in r['left_out']:
        print('left out: ' + n)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog='agentic-web', description=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('serve', help='run the web console')
    p.add_argument('--runs-dir', type=Path, default=Path(os.environ.get('AGENTIC_RUNS_DIR') or 'runs'), help='a run directory, or a directory of them')
    p.add_argument('--host', default='127.0.0.1', help='127.0.0.1 = this machine only. Any other address exposes all logs without a login')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--allow-host', action='append', default=[], metavar='NAME', help='accept this Host header too, e.g. behind a tunnel')
    p.add_argument('--no-ros', action='store_true', help='files only')
    p.set_defaults(f=serve)
    p = sub.add_parser('export', help='write one self-contained HTML file')
    p.add_argument('--run-dir', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--max-mb', type=float, default=15, help='size limit of the file (default 15)')
    p.add_argument('--no-video', action='store_true')
    p.set_defaults(f=export)
    a = ap.parse_args(argv)
    return a.f(a)


if __name__ == '__main__':
    sys.exit(main())
