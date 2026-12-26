"""Measure VLM localisation error on synthetic renders with known truth. Uses real VLM calls (one per image)."""
import argparse
import json
import math
from pathlib import Path
from typing import List, Literal

import numpy as np

from . import perception as P
from .geometry import PLANES, wrap90
from .scenes import build_scenes, BOX_HOME, BOX_MOVED
from .synthetic import default_camera, render
from .vlm import Strict, VLMClient


class CubeA(Strict):
    color: Literal['red', 'green', 'blue', 'yellow']
    center: P.Pixel = P.pixel_field(description='centre of the top face, [x, y] pixels')
    angle_deg: float = P.Field(description='angle of a top-face edge from the image x axis, clockwise on screen, '
                                           'in degrees, -45 to 45')
    corner_a: P.Pixel = P.pixel_field(description='one corner of the top face')
    corner_b: P.Pixel = P.pixel_field(description='a corner of the top face adjacent to corner_a')


class SceneA(Strict):
    cubes: List[CubeA]


def errors(truth, est):
    return 1000 * math.dist(truth[:2], est[:2]), abs(math.degrees(wrap90(truth[2] - est[2])))


def run(vlm, seed, n, methods, cam=None):
    cam = cam or default_camera()
    rows = []
    for i, sc in enumerate(build_scenes(seed, n_b=n, n_d=0)[:n]):
        sc['box'] = list(BOX_HOME if i % 2 == 0 else BOX_MOVED)
        img = render(sc, cam, seed + i)
        h, w = img.shape[:2]
        prompt = P.LOCATE_PROMPT.format(w=w, h=h)
        if 'angle' in methods:
            seen, _ = vlm.ask('measure_angle', P.LOCATE_SYSTEM, prompt, SceneA, img)
            for c in seen.cubes:
                t = sc['cubes'][f'cube_{c.color}']
                xy = cam.to_world(*c.center, PLANES['cube_top'])
                a = math.radians(c.angle_deg)
                far = (c.center[0] + 20 * math.cos(a), c.center[1] + 20 * math.sin(a))
                for m, yaw in (('centre+angle', cam.edge_yaw(c.center, far, PLANES['cube_top'])),
                               ('centre+2corners', cam.edge_yaw(c.corner_a, c.corner_b, PLANES['cube_top']))):
                    rows.append((m, *errors(t, (*xy, yaw))))
                # what ignoring the cube height would cost
                rows.append(('centre projected to table plane (wrong)', *errors(t, (*cam.to_world(*c.center, 0), t[2]))))
            rows += [('missed cube (angle)', math.nan, math.nan)] * (4 - len(seen.cubes))
        if 'corners' in methods:
            seen, _ = vlm.ask('measure_corners', P.LOCATE_SYSTEM, prompt, P.SceneSeen, img)
            est = P.to_world(seen, cam)
            for c in est['cubes']:
                rows.append(('4 corners', *errors(sc['cubes'][c['name']], (c['x'], c['y'], c['yaw']))))
            for c in seen.cubes:
                t = sc['cubes'][f'cube_{c.color}']
                rows.append(('centre (in 4-corner call)', *errors(t, (*cam.to_world(*c.center, PLANES['cube_top']), t[2]))))
            rows += [('missed cube (4 corners)', math.nan, math.nan)] * (4 - len(est['cubes']))
            if est['box']:
                b = est['box']
                rows.append(('box, 4 corners', *errors(sc['box'], (b['x'], b['y'], b['yaw']))))
                rows.append(('box, centre pixel', *errors(sc['box'], (*cam.to_world(*seen.box.center, PLANES['box_rim']), 0))))
            else:
                rows.append(('missed box', math.nan, math.nan))
    return rows


def summary(rows):
    out = []
    for m in dict.fromkeys(r[0] for r in rows):
        e = np.array([r[1:] for r in rows if r[0] == m], float)
        out.append(dict(method=m, n=len(e), pos_median_mm=float(np.median(e[:, 0])), pos_max_mm=float(e[:, 0].max()),
                        yaw_median_deg=float(np.median(e[:, 1])), yaw_max_deg=float(e[:, 1].max())))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--seed', type=int, default=100)
    ap.add_argument('--images', type=int, default=3)
    ap.add_argument('--methods', nargs='+', default=['corners'], choices=['corners', 'angle'])
    ap.add_argument('--out', type=Path, default=Path('runs/localisation'))
    a = ap.parse_args()
    vlm = VLMClient(a.out)
    s = summary(run(vlm, a.seed, a.images, a.methods))
    (a.out / f'summary_seed{a.seed}.json').write_text(json.dumps(dict(rows=s, **vlm.totals()), indent=1))
    for r in s:
        print(f"{r['method']:42s} n={r['n']:3d}  pos median {r['pos_median_mm']:.1f} max {r['pos_max_mm']:.1f} mm   "
              f"yaw median {r['yaw_median_deg']:.1f} max {r['yaw_max_deg']:.1f} deg")
    print(vlm.totals())


if __name__ == '__main__':
    main()
