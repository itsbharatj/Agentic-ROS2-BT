"""Seeded scenes and the A/B/C/D phase plan. Both policies get identical scenes."""
import math
import random

from .geometry import CUBE_NAMES

REGION = (0.24, 0.39, -0.24, 0.08)  # beyond x = 0.39 the arm cannot reach the approach height
MIN_SEP = 0.09
BOX_HOME = (0.30, 0.27, 0.0)
BOX_MOVED = (0.36, 0.23, 0.0)


def sample_cubes(rng, region=REGION, min_sep=MIN_SEP):
    while True:
        pts = []
        for _ in range(500):
            p = (rng.uniform(region[0], region[1]), rng.uniform(region[2], region[3]))
            if all(math.dist(p, q) >= min_sep for q in pts):
                pts.append(p)
                if len(pts) == len(CUBE_NAMES):
                    return {n: [round(p[0], 4), round(p[1], 4), round(rng.uniform(-math.pi / 4, math.pi / 4), 4)]
                            for n, p in zip(CUBE_NAMES, pts)}


def build_scenes(seed, n_b=3, n_d=2, box_home=BOX_HOME, box_moved=BOX_MOVED):
    rng = random.Random(seed)
    phases = ['A'] + ['B'] * n_b + ['C'] + ['D'] * n_d
    return [dict(index=i, phase=p, cubes=sample_cubes(rng), box=list(box_home if p in 'AB' else box_moved))
            for i, p in enumerate(phases)]
