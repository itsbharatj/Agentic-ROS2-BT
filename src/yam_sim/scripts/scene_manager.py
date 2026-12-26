#!/usr/bin/env python3
"""/sim/reset and /sim/ground_truth. The only node that touches simulator state; policies must not call ground truth."""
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
HALF = 0.02
BOX_HALF = 0.09
MIN_Z, RIM_Z = 0.015, 0.08
# parking places for cubes a scene does not use, on the table behind the overhead view
PARK = {n: (-0.27 , -0.45 + 0.08 * i) for i, n in enumerate(CUBES)}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def inside(cube, box):
    """Cube centre between the walls, below the rim, and resting above the table (not sunk into or through it)."""
    dx, dy, c, s = cube[0] - box[0], cube[1] - box[1], math.cos(box[2]), math.sin(box[2])
    return abs(dx * c + dy * s) < BOX_HALF and abs(dy * c - dx * s) < BOX_HALF and MIN_Z <= cube[2] < RIM_Z


class SceneManager(Node):
    def __init__(self):
        super().__init__('scene_manager')
        self.poses, self.stamp, self.lock = {}, 0, threading.Lock()
        self.create_subscription(TFMessage, '/sim/_poses', self.on_poses, qos_profile_sensor_data)
        self.set_pose = self.create_client(SetEntityPose, '/world/yam_cell/set_pose', callback_group=ReentrantCallbackGroup())
        group = MutuallyExclusiveCallbackGroup()
        self.create_service(ResetScene, '/sim/reset', self.on_reset, callback_group=group)
        self.create_service(GetGroundTruth, '/sim/ground_truth', self.on_truth, callback_group=group)

    def on_poses(self, msg):
        with self.lock:
            self.stamp += 1
            for t in msg.transforms:
                if t.child_frame_id in CUBES or t.child_frame_id == 'box':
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
            box = [float(v) for v in scene['box']] if scene.get('box') else None
            if set(cubes) - set(CUBES) or any(len(p) != 3 for p in cubes.values()) or (box and len(box) != 3):
                raise ValueError('unknown cube name or pose that is not [x, y, yaw]')
        except (ValueError, TypeError, KeyError, AttributeError) as e:
            res.success, res.message = False, f'bad scene_json: {e}'
            return res
        if not self.set_pose.wait_for_service(timeout_sec=10):
            res.success, res.message = False, 'simulator not reachable'
            return res
        want = {n: cubes.get(n, [*PARK[n], 0.0]) for n in CUBES}
        problems = []
        for attempt in range(3):
            # lift everything out of the way first, so that no cube is put into another one
            for i, n in enumerate(CUBES):
                self.place(n, *PARK[n], 0.2 , 0.0)
            if box:
                self.place('box', box[0], box[1], 0.0, box[2])
            for n, (x, y, yaw) in want.items():
                self.place(n, x, y, HALF + 0.0005, yaw)
            time.sleep(0.4)
            now, later = self.fresh(), None
            time.sleep(0.2)
            later = self.fresh()
            problems = self.check(want, box, now, later)
            if not problems:
                break
        res.success, res.message = not problems, '; '.join(problems) or 'ok'
        return res

    @staticmethod
    def check(want, box, now, later):
        bad = []
        if not later or not now:
            return ['no poses from the simulator']
        for n, (x, y, _) in want.items():
            p, q = later[n].translation, now[n].translation
            if math.dist((p.x, p.y, p.z), (x, y, HALF)) > 0.004:
                bad.append(f'{n} is at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')
            elif math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)) > 0.001:
                bad.append(f'{n} still moves')
        if box:
            p = later['box'].translation
            if math.hypot(p.x - box[0], p.y - box[1]) > 0.002:
                bad.append('box did not move')
        return bad

    def on_truth(self, _req, res):
        poses = self.fresh()
        if 'box' not in poses:
            res.state_json = json.dumps({'error': 'no poses from the simulator'})
            return res
        b = poses['box']
        box = (b.translation.x, b.translation.y, yaw_of(b.rotation))
        cubes = {n: (poses[n].translation.x, poses[n].translation.y, poses[n].translation.z) for n in CUBES}
        out = {'cubes': {n: [round(v, 4) for v in p] for n, p in cubes.items()}, 'box': [round(v, 4) for v in box],
               'in_box': [n for n, p in cubes.items() if inside(p, box)]}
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
