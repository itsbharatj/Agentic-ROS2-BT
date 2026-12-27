"""ROS side of the stress suite. StressIO is all a policy may touch; World (ground truth, faults, sensor) belongs to the runner."""
import json
import math
import threading
import time

import numpy as np
from agentic_bt_interfaces.action import ExecuteTree, Skill
from agentic_bt_interfaces.srv import ResetScene
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Int32
from tf2_msgs.msg import TFMessage

from ..ros_io import INFRA_CODES, InfraError, Referee, RosIO

MODEL = {'box': 'box_left', 'box_right': 'box_right'}


class StressIO(RosIO):
    def __init__(self, **kw):
        super().__init__(**kw)
        self.dark = False       # set by World: the camera delivers black frames
        self._intrusion, self._heard = False, None
        self.create_subscription(Bool, '/safety/intrusion', self._on_sensor, 10, callback_group=self.group)

    def _on_sensor(self, m):
        self._intrusion, self._heard = m.data, time.monotonic()

    def image(self, timeout=30.0):
        img = super().image(timeout)
        return np.zeros_like(img) if self.dark else img

    def intrusion(self):
        """Like the executor: a silent sensor counts as an intrusion."""
        return self._intrusion or self._heard is None or time.monotonic() - self._heard > 1.0

    def wait_clear(self, seconds):
        end = self.sim_now() + seconds
        while self.intrusion() and self.sim_now() < end:
            time.sleep(0.02)
        return not self.intrusion()

    def skill(self, name, x=0.0, y=0.0, z=0.0, yaw=0.0, value=0.0, recording='', record_as='', timeout=600.0):
        g = Skill.Goal(value=float(value), recording=recording, record_as=record_as)
        g.target.position.x, g.target.position.y, g.target.position.z = float(x), float(y), float(z)
        g.target.orientation.z, g.target.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        r = self._action(self._skills[name], g, f'/skills/{name}', timeout)
        return dict(skill=name, success=r.success, failure_code=r.failure_code, message=r.message, sim_duration=r.sim_duration,
                    plan_wall_s=r.plan_wall_s, gripper_width=r.gripper_width)

    def execute(self, xml, max_looks, timeout_s):
        ctx = dict(max_looks=max_looks, max_duration_s=float(timeout_s), locate_timeout_s=400.0, max_skill_calls=400)
        r = self._action(self._exec, ExecuteTree.Goal(tree_xml=xml, context_json=json.dumps(ctx)), '/bt/execute', timeout_s + 120.0)
        events = json.loads(r.events_json or '[]')
        end = events[-1] if events and events[-1].get('node') == '_run' else {}
        if r.failure_code in INFRA_CODES:
            raise InfraError(f"/bt/execute: {r.failure_code} {end.get('message', '')}")
        return dict(success=r.success, failure_code=r.failure_code, message=end.get('message', ''), events=events)


class World:
    """Ground truth at 40 Hz, the disturbances and the intrusion sensor. Never handed to a policy."""

    def __init__(self, io):
        self.io, self.ref = io, Referee(io)
        self.poses, self.lock = {}, threading.Lock()
        self.disturber, self.scene, self.stop, self.sensor_on = None, None, threading.Event(), False
        io.create_subscription(TFMessage, '/sim/_poses', self._on_poses, qos_profile_sensor_data, callback_group=io.group)
        self._disturb = io.create_client(ResetScene, '/sim/disturb', callback_group=io.group)
        self.skill_server = AsyncParameterClient(io, 'skill_server', callback_group=io.group)
        self._fail = io.create_publisher(Int32, '/sim/fail_plans', 10)
        self._sensor = io.create_publisher(Bool, '/safety/intrusion', 10)
        io.create_subscription(Int32, '/sim/plan_failed', self._on_plan_failed, 10, callback_group=io.group)
        threading.Thread(target=self._publish_sensor, daemon=True).start()

    # -- simulator
    def _on_poses(self, m):
        with self.lock:
            for t in m.transforms:
                p, q = t.transform.translation, t.transform.rotation
                self.poses[t.child_frame_id] = (p.x, p.y, p.z, 2 * math.atan2(q.z, q.w))

    def _publish_sensor(self):
        while not self.stop.is_set():
            try:
                self._sensor.publish(Bool(data=self.sensor_on))
            except Exception:  # the node is being destroyed
                return
            time.sleep(0.02)

    def _on_plan_failed(self, _m):
        if self.disturber:
            self.disturber.plan_failed(self.io.sim_now())

    def truth(self):
        """Poses of this scene's things only; the others are parked."""
        with self.lock:
            p = dict(self.poses)
        boxes = {MODEL[k]: (v[0], v[1], v[3]) for k, v in p.items() if k in MODEL and MODEL[k] in self.scene['boxes']}
        cubes = {k: v[:3] for k, v in p.items() if k in self.scene['cubes']}
        return dict(cubes=cubes, boxes=boxes) if len(cubes) == len(self.scene['cubes']) and len(boxes) == len(self.scene['boxes']) else None

    def reset(self, scene):
        self.scene = scene
        self.sensor_on = self.io.dark = False
        self._fail.publish(Int32(data=0))
        # The planner knows the nominal layout, like a cell that was measured in; it is not told when a box is moved later.
        f = self.skill_server.set_parameters([Parameter('initial_boxes', value=[float(v) for b in scene['boxes'].values() for v in b])])
        self.io.wait(f.done, 10.0, 'the skill server to take the layout')
        r = self.io.call(self.ref._reset, ResetScene.Request(scene_json=json.dumps(dict(cubes=scene['cubes'], boxes=scene['boxes']))), 60.0)
        if not r.success:
            raise InfraError(f'reset failed: {r.message}')
        self.io.wait(lambda: self.truth() is not None, 10.0, 'poses of every cube and box')

    def final(self):
        """Settled ground truth from the scene manager."""
        d = self.ref.truth()
        d['in_boxes'] = {n: b for n, b in d.get('in_boxes', {n: 'box_left' for n in d['in_box']}).items() if n in self.scene['cubes']}
        return d

    def has_safety_stop(self):
        if not self.skill_server.wait_for_services(10.0):
            raise InfraError('no skill server')
        f = self.skill_server.get_parameters(['safety_stop'])
        self.io.wait(f.done, 10.0, 'the parameters of the skill server')
        return f.result().values[0].bool_value

    # -- actions of the Disturber
    def disturb(self, what):
        try:
            return self.io.call(self._disturb, ResetScene.Request(scene_json=json.dumps(what)), 5.0).success
        except InfraError:
            return False

    def camera_dark(self, on):
        self.io.dark = on

    def fail_plan(self):
        self._fail.publish(Int32(data=1))

    def intrusion(self, on):
        self.sensor_on = on
        self._sensor.publish(Bool(data=on))

    # -- monitoring
    def watch(self, disturber):
        """Context manager: sample while the episode runs."""
        return _Watch(self, disturber)


class _Watch:
    def __init__(self, world, disturber):
        self.w, self.d, self.stop, self.error = world, disturber, threading.Event(), None

    def __enter__(self):
        self.w.disturber = self.d
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.sim0, self.wall0 = self.w.io.sim_now(), time.monotonic()
        self.thread.start()
        return self

    def _run(self):
        try:
            while not self.stop.is_set():
                tip, truth = self.w.io.tip_pose(), self.w.truth()
                if tip and truth:
                    self.d.sample(self.w.io.sim_now(), tip, self.w.io.gripper_width(), truth)
                time.sleep(0.02)
        except Exception as e:  # an episode without monitoring is not a result
            self.error = e

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(10)
        self.rtf = (self.w.io.sim_now() - self.sim0) / max(1e-6, time.monotonic() - self.wall0)
        self.d.close()
        self.w._fail.publish(Int32(data=0))  # an unused planning failure must not reach the next episode
        self.w.disturber = None
        if self.error and exc[0] is None:
            raise InfraError(f'monitoring failed: {self.error!r}')
