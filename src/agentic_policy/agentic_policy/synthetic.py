"""Synthetic overhead renders with known truth. For tests and for measuring localisation error only."""
import cv2
import numpy as np

from .geometry import BOX_INNER, BOX_WALL_H, CUBE, Camera, square_corners

BGR = {'cube_red': (40, 40, 200), 'cube_green': (60, 160, 50), 'cube_blue': (190, 90, 40), 'cube_yellow': (40, 200, 225)}


def default_camera():
    return Camera(1000.0, 1000.0, 480.0, 360.0)


def _poly(img, cam, pts3, color):
    p = np.array([cam.to_pixel(*q) for q in pts3])
    cv2.fillConvexPoly(img, np.round(p * 16).astype(np.int32), color, cv2.LINE_AA, 4)


def _prism(img, cam, corners, z0, z1, color):
    """Draw visible sides, then the top."""
    n = len(corners)
    cp = np.asarray(cam.position[:2])
    mid = np.mean(corners, axis=0)
    for i in range(n):
        a, b = np.array(corners[i]), np.array(corners[(i + 1) % n])
        e = (a + b) / 2
        normal = np.array([(b - a)[1], -(b - a)[0]])
        if normal @ (e - mid) < 0:
            normal = -normal
        if normal @ (cp - e) > 0:  # side faces the camera
            shade = 0.55 + 0.15 * (i % 2)
            _poly(img, cam, [(*a, z0), (*b, z0), (*b, z1), (*a, z1)], tuple(int(c * shade) for c in color))
    _poly(img, cam, [(*c, z1) for c in corners], color)


def render(scene, cam=None, seed=0):
    """scene = {"cubes": {name: [x, y, yaw]}, "box": [x, y, yaw]} -> BGR image."""
    cam = cam or default_camera()
    rng = np.random.default_rng(seed)
    img = np.full((cam.height * 2, cam.width * 2, 3), (168, 178, 186), np.uint8)
    big = Camera(cam.fx * 2, cam.fy * 2, cam.cx * 2 + .5, cam.cy * 2 + .5, cam.width * 2, cam.height * 2,
                 cam.position, cam.rotation)
    _prism(img, big, square_corners(0, 0, 0, 0.055), 0, 0.09, (60, 60, 60))  # robot base
    bx, by, byaw = scene['box']
    t, h = 0.005, BOX_INNER / 2
    outer, inner = square_corners(bx, by, byaw, h + t), square_corners(bx, by, byaw, h)
    wood = (70, 110, 150)
    _prism(img, big, outer, 0, BOX_WALL_H, wood)
    # Inside: far-side walls are seen through the opening. Clip to the opening polygon.
    inside = img.copy()
    _poly(inside, big, [(*c, 0) for c in square_corners(bx, by, byaw, h * 1.5)], (45, 75, 105))
    for i in range(4):
        a, b = inner[i], inner[(i + 1) % 4]
        _poly(inside, big, [(*a, 0), (*b, 0), (*b, BOX_WALL_H), (*a, BOX_WALL_H)], (50 + 8 * i, 82 + 8 * i, 115 + 8 * i))
    _poly(inside, big, [(*c, 0) for c in inner], (45, 75, 105))
    for name, (x, y, yaw) in scene['cubes'].items():
        if np.hypot(x - bx, y - by) < h:
            _prism(inside, big, square_corners(x, y, yaw, CUBE / 2), 0, CUBE, BGR[name])
    mask = np.zeros(img.shape[:2], np.uint8)
    _poly(mask, big, [(*c, BOX_WALL_H) for c in inner], 255)
    img[mask > 0] = inside[mask > 0]
    for name, (x, y, yaw) in scene['cubes'].items():
        if np.hypot(x - bx, y - by) >= h:
            _prism(img, big, square_corners(x, y, yaw, CUBE / 2), 0, CUBE, BGR[name])
    img = cv2.resize(img, (cam.width, cam.height), interpolation=cv2.INTER_AREA).astype(np.int16)
    img += rng.normal(0, 2.5, img.shape).astype(np.int16)
    return np.clip(img, 0, 255).astype(np.uint8)
