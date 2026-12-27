#!/usr/bin/env python3
"""/sim/reset, /sim/disturb and /sim/ground_truth. The only node that touches simulator state; policies must not call ground truth."""
import json
import math
import threading
import time

import rclpy
from agentic_bt_interfaces.srv import GetGroundTruth, ResetScene
from geometry_msgs.msg import Quaternion
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from tf2_msgs.msg import TFMessage

CUBES = ('cube_red', 'cube_green', 'cube_blue', 'cube_yellow')
MORE_CUBES = ('cube_orange', 'cube_pink', 'cube_purple', 'cube_black')   # only in the stress world
MODEL = {'box_left': 'box', 'box_right': 'box_right'}                    # box name -> model name
HALF = 0.02
BOX_HALF = 0.09
MIN_Z, RIM_Z = 0.015, 0.08
# parking places for cubes a scene does not use, on the table behind the overhead view
PARK = {n: (-0.27 + 0.08 * (i // 4), -0.45 + 0.08 * (i % 4)) for i, n in enumerate(CUBES + MORE_CUBES)}
PARK_BOX = {'box_left': (-0.17, 0.46), 'box_right': (-0.17, 0.25)}
CARRY_ALONG = 0.10  # cubes in a box that is moved are lifted by this much, so that they fall back in and touch no wall


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def inside(cube, box):
    """Cube centre between the walls, below the rim, and resting above the table (not sunk into or through it)."""
    dx, dy, c, s = cube[0] - box[0], cube[1] - box[1], math.cos(box[2]), math.sin(box[2])
    return abs(dx * c + dy * s) < BOX_HALF and abs(dy * c - dx * s) < BOX_HALF and MIN_Z <= cube[2] < RIM_Z


class SceneManager(Node):
    def __init__(self):
        super().__init__('scene_manager')
        stress = self.declare_parameter('stress', False).value
        self.cubes = CUBES + (MORE_CUBES if stress else ())
        self.boxes = tuple(MODEL) if stress else ('box_left',)
        self.poses, self.stamp, self.lock = {}, 0, threading.Lock()
        self.create_subscription(TFMessage, '/sim/_poses', self.on_poses, qos_profile_sensor_data)
        self.set_pose = self.create_client(SetEntityPose, '/world/yam_cell/set_pose', callback_group=ReentrantCallbackGroup())
        group = MutuallyExclusiveCallbackGroup()
        self.create_service(ResetScene, '/sim/reset', self.on_reset, callback_group=group)
        self.create_service(ResetScene, '/sim/disturb', self.on_disturb, callback_group=group)
        self.create_service(GetGroundTruth, '/sim/ground_truth', self.on_truth, callback_group=group)

    def on_poses(self, msg):
        with self.lock:
            self.stamp += 1
            for t in msg.transforms:
                if t.child_frame_id in self.cubes or t.child_frame_id in MODEL.values():
                    self.poses[t.child_frame_id] = t.transform

    def fresh(self, n=3, timeout=5.0):
        """Wait for n new pose messages, then return a copy."""
        goal, end = self.stamp + n, time.monotonic() + timeout
        while self.stamp < goal and time.monotonic() < end:
            time.sleep(0.01)
        with self.lock:
            return dict(self.poses) if self.stamp >= goal else {}

    def place(self, name, x, y, z, yaw):
        req = SetEntityPose.Request()
        req.entity.name, req.entity.type = name, Entity.MODEL
        req.pose.position.x, req.pose.position.y, req.pose.position.z = float(x), float(y), float(z)
        req.pose.orientation = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        fut = self.set_pose.call_async(req)
        end = time.monotonic() + 5
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.002)
        return fut.done() and fut.result().success

    def on_reset(self, req, res):
        try:
            scene = json.loads(req.scene_json)
            cubes = {n: [float(v) for v in p] for n, p in scene.get('cubes', {}).items()}
            boxes = {n: [float(v) for v in p] for n, p in scene.get('boxes', {}).items()}
            if scene.get('box'):
                boxes['box_left'] = [float(v) for v in scene['box']]
            if set(cubes) - set(self.cubes) or set(boxes) - set(self.boxes) or any(len(p) != 3 for p in [*cubes.values(), *boxes.values()]):
                raise ValueError('unknown cube or box name, or pose that is not [x, y, yaw]')
        except (ValueError, TypeError, KeyError, AttributeError) as e:
            res.success, res.message = False, f'bad scene_json: {e}'
            return res
        if not self.set_pose.wait_for_service(timeout_sec=10):
            res.success, res.message = False, 'simulator not reachable'
            return res
        want = {n: cubes.get(n, [*PARK[n], 0.0]) for n in self.cubes}
        if 'boxes' in scene:
            boxes = {n: boxes.get(n, [*PARK_BOX[n], 0.0]) for n in self.boxes}
        problems = []
        for attempt in range(3):
            # lift everything out of the way first, so that no cube is put into another one
            for n in self.cubes:
                self.place(n, *PARK[n], 0.2, 0.0)
            for n, b in boxes.items():
                self.place(MODEL[n], b[0], b[1], 0.0, b[2])
            for n, (x, y, yaw) in want.items():
                self.place(n, x, y, HALF + 0.0005, yaw)
            time.sleep(0.4)
            now, later = self.fresh(), None
            time.sleep(0.2)
            later = self.fresh()
            problems = self.check(want, boxes, now, later)
            if not problems:
                break
        res.success, res.message = not problems, '; '.join(problems) or 'ok'
        return res

    @staticmethod
    def check(want, boxes, now, later):
        bad = []
        if not later or not now:
            return ['no poses from the simulator']
        for n, (x, y, _) in want.items():
            p, q = later[n].translation, now[n].translation
            if math.dist((p.x, p.y, p.z), (x, y, HALF)) > 0.004:
                bad.append(f'{n} is at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')
            elif math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)) > 0.001:
                bad.append(f'{n} still moves')
        for n, b in boxes.items():
            p = later[MODEL[n]].translation
            if math.hypot(p.x - b[0], p.y - b[1]) > 0.002:
                bad.append(f'{n} did not move')
        return bad

    def on_disturb(self, req, res):
        """Fault injection: {"cubes": {name: [x, y, yaw]}, "boxes": {name: [x, y, yaw]}}. Moves things at once and does not wait
        for them to settle. Cubes in a moved box go with it."""
        try:
            d = json.loads(req.scene_json)
            ok = True
            for n, (x, y, yaw) in d.get('cubes', {}).items():
                ok &= n in self.cubes and self.place(n, x, y, HALF + 0.0005, yaw)
            for n, (x, y, yaw) in d.get('boxes', {}).items():
                with self.lock:
                    poses = dict(self.poses)
                b = poses[MODEL[n]]
                old = (b.translation.x, b.translation.y, yaw_of(b.rotation))
                c, s = math.cos(yaw - old[2]), math.sin(yaw - old[2])
                for k in self.cubes:
                    p = poses[k].translation
                    if inside((p.x, p.y, p.z), old):
                        dx, dy = p.x - old[0], p.y - old[1]
                        ok &= self.place(k, x + c * dx - s * dy, y + s * dx + c * dy, p.z + CARRY_ALONG, yaw_of(poses[k].rotation) + yaw - old[2])
                ok &= self.place(MODEL[n], x, y, 0.0, yaw)
            res.success, res.message = bool(ok), 'ok' if ok else 'the simulator did not confirm every move'
        except (ValueError, TypeError, KeyError, AttributeError) as e:
            res.success, res.message = False, f'bad scene_json: {e!r}'
        return res

    def on_truth(self, _req, res):
        poses = self.fresh()
        if 'box' not in poses:
            res.state_json = json.dumps({'error': 'no poses from the simulator'})
            return res
        boxes = {n: (b.translation.x, b.translation.y, yaw_of(b.rotation)) for n in self.boxes for b in [poses[MODEL[n]]]}
        cubes = {n: (poses[n].translation.x, poses[n].translation.y, poses[n].translation.z) for n in self.cubes}
        hits = {n: next((k for k, b in boxes.items() if inside(p, b)), None) for n, p in cubes.items()}
        out = {'cubes': {n: [round(v, 4) for v in p] for n, p in cubes.items()}, 'box': [round(v, 4) for v in boxes['box_left']],
               'in_box': [n for n, k in hits.items() if k]}
        if len(boxes) > 1:
            out.update(boxes={n: [round(v, 4) for v in b] for n, b in boxes.items()}, in_boxes={n: k for n, k in hits.items() if k})
        res.state_json = json.dumps(out)
        return res


def main():
    rclpy.init()
    node, ex = SceneManager(), MultiThreadedExecutor(4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
