"""Shared constants from docs/CONTRACT.md and pixel <-> world projection."""
import math
from dataclasses import dataclass, field

import numpy as np

CUBE = 0.04
CUBE_NAMES = ('cube_red', 'cube_green', 'cube_blue', 'cube_yellow')
BOX_INNER = 0.18
BOX_WALL_H = 0.08
CAM_POS = (0.32, 0.03, 1.0)
PLANES = {'table': 0.0, 'cube_top': CUBE, 'box_rim': BOX_WALL_H}

# Columns are the camera's right, down and forward axes in world, for a camera looking straight down.
_ORIENT = {
    '+x': ((0, -1, 0), (-1, 0, 0)), '-x': ((0, 1, 0), (1, 0, 0)),
    '+y': ((1, 0, 0), (0, -1, 0)), '-y': ((-1, 0, 0), (0, 1, 0)),
}


def down_rotation(image_up):
    right, down = (np.array(v, float) for v in _ORIENT[image_up])
    return np.column_stack([right, down, np.cross(right, down)])


def wrap90(a):
    """Cube yaw is only defined modulo 90 degrees; return it in [-pi/4, pi/4)."""
    return (a + math.pi / 4) % (math.pi / 2) - math.pi / 4


def wrap180(a):
    return (a + math.pi / 2) % math.pi - math.pi / 2


@dataclass
class Camera:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int = 960
    height: int = 720
    position: tuple = CAM_POS
    rotation: np.ndarray = field(default_factory=lambda: down_rotation('+x'))  # world from optical

    @classmethod
    def from_info(cls, k, width, height, d=(), position=CAM_POS, rotation=None):
        if any(abs(x) > 1e-9 for x in d):
            raise ValueError('lens distortion is not supported')
        if k[0] <= 0 or k[4] <= 0:
            raise ValueError('camera_info has no focal length')
        return cls(k[0], k[4], k[2], k[5], width, height, tuple(position),
                   down_rotation('+x') if rotation is None else np.asarray(rotation, float))

    def to_world(self, u, v, z):
        """Point where the ray through pixel (u, v) meets the horizontal plane at height z."""
        ray = self.rotation @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        if abs(ray[2]) < 1e-9 or (z - self.position[2]) / ray[2] <= 0:
            raise ValueError('pixel ray does not meet that plane')
        p = np.asarray(self.position) + ray * (z - self.position[2]) / ray[2]
        return float(p[0]), float(p[1])

    def to_pixel(self, x, y, z):
        p = self.rotation.T @ (np.array([x, y, z], float) - np.asarray(self.position))
        return float(self.fx * p[0] / p[2] + self.cx), float(self.fy * p[1] / p[2] + self.cy)

    def edge_yaw(self, p1, p2, z):
        """World direction of the line through two pixels lying at height z."""
        (x1, y1), (x2, y2) = self.to_world(*p1, z), self.to_world(*p2, z)
        if math.hypot(x2 - x1, y2 - y1) < 0.005:
            raise ValueError('edge pixels are too close together')
        return math.atan2(y2 - y1, x2 - x1)


def square_corners(x, y, yaw, half):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((half, half), (half, -half), (-half, -half), (-half, half))]
