"""ROS side of the policies. RosIO is all a policy may touch; Referee (reset, ground truth) belongs to the experiment runner."""
import json
import math
import threading
import time

import numpy as np
import rclpy
from agentic_bt_interfaces.action import ExecuteTree, Skill
from agentic_bt_interfaces.srv import DescribeNodes, GetGroundTruth, Locate, ResetScene, ValidateTree
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import Camera, wrap180

SKILLS = ('home', 'approach', 'grasp', 'carry', 'place_at', 'replay', 'move_to', 'set_gripper')


# /bt/execute failure codes that say the system broke, not that the tree or the robot failed at the task
INFRA_CODES = ('server_unavailable', 'cancel_unconfirmed', 'tree_exception', 'canceled')


class InfraError(RuntimeError):
    """The simulator, a server or a topic did not respond. Not the policy's fault; the episode has to be run again."""


def to_bgr(msg):
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    if msg.encoding == 'rgb8':
        a = a[:, :, ::-1]
    elif msg.encoding != 'bgr8':
        raise InfraError(f'unsupported image encoding {msg.encoding}')
    return a.copy()


class RosIO(Node):
    def __init__(self, name='agentic_policy', use_sim_time=True):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=use_sim_time)])
        g = self.group = ReentrantCallbackGroup()
        self._img, self._info, self._joints = None, None, {}
        self._locate_handler = None
        self.create_subscription(Image, '/overhead/image', lambda m: setattr(self, '_img', m), qos_profile_sensor_data,
                                 callback_group=g)
        self.create_subscription(CameraInfo, '/overhead/camera_info', lambda m: setattr(self, '_info', m),
                                 qos_profile_sensor_data, callback_group=g)
        self.create_subscription(JointState, '/joint_states', self._on_joints, qos_profile_sensor_data, callback_group=g)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._skills = {s: ActionClient(self, Skill, f'/skills/{s}', callback_group=g) for s in SKILLS}
        self._exec = ActionClient(self, ExecuteTree, '/bt/execute', callback_group=g)
        self._validate = self.create_client(ValidateTree, '/bt/validate', callback_group=g)
        self._describe = self.create_client(DescribeNodes, '/bt/describe', callback_group=g)
        self.create_service(Locate, '/agent/locate', self._on_locate, callback_group=g)
        self._status = self.create_publisher(String, '/agent/status', 10)

    # -- plumbing
    def _on_joints(self, m):
        self._joints.update(zip(m.name, m.position))

    def _on_locate(self, _, res):
        h = self._locate_handler
        try:
            res.success, objects = h() if h else (False, dict(error='no vlm_bt episode is running'))
        except Exception as e:  # must answer, or the tree would hang until its timeout
            self.get_logger().error(f'locate failed: {e!r}')
            res.success, objects = False, dict(error=repr(e))
        res.objects_json = json.dumps(objects)
        return res

    def wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > end:
                raise InfraError(f'timed out after {timeout} s waiting for {what}')
            time.sleep(0.005)

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise InfraError(f'service {client.srv_name} is not available')
        f = client.call_async(request)
        self.wait(f.done, timeout, client.srv_name)
        return f.result()

    def _action(self, client, goal, name, timeout):
        if not client.wait_for_server(timeout_sec=30.0):
            raise InfraError(f'action {name} is not available')
        f = client.send_goal_async(goal)
        self.wait(f.done, 30.0, f'{name} to accept the goal')
        handle = f.result()
        if not handle.accepted:
            raise InfraError(f'{name} rejected the goal')
        r = handle.get_result_async()
        try:
            return self._result(handle, r, name, timeout)
        except BaseException:  # also Ctrl-C: never leave the arm running on its own
            handle.cancel_goal_async()
            try:
                self.wait(r.done, 20.0, f'{name} to stop')
            except InfraError:
                pass
            raise

    def _result(self, _handle, future, name, timeout):
        self.wait(future.done, timeout, f'{name} to finish')
        return future.result().result

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep_sim(self, s, timeout=60.0):
        end = self.sim_now() + s
        self.wait(lambda: self.sim_now() >= end, timeout, 'sim time to advance')

    # -- what policies use
    def image(self, timeout=30.0):
        """First overhead image taken after this call (so after the last motion)."""
        t0 = self.sim_now()
        self.wait(lambda: self._img is not None and Time.from_msg(self._img.header.stamp).nanoseconds * 1e-9 > t0, timeout,
                  'a new overhead image')
        return to_bgr(self._img)

    def camera(self):
        self.wait(lambda: self._info is not None, 30.0, 'camera_info')
        i = self._info
        return Camera.from_info(i.k, i.width, i.height, i.d)

    def tip_pose(self):
        """(x, y, z, yaw) of the fingertip point, or None. Contract: at yaw 0 the fingers open along world y."""
        try:
            t = self._tf.lookup_transform('world', 'tcp', Time()).transform
        except TransformException:
            return None
        q, p = t.rotation, t.translation
        # tcp x axis = finger opening axis
        ax, ay = 1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.w * q.z)
        return p.x, p.y, p.z, wrap180(math.atan2(ay, ax) - math.pi / 2)

    def gripper_width(self):
        j = self._joints
        return j['joint7'] + j['joint8'] if 'joint7' in j and 'joint8' in j else None

    def skill(self, name, x=0.0, y=0.0, z=0.0, yaw=0.0, value=0.0, timeout=600.0, recording='', record_as=''):
        g = Skill.Goal(recording=recording, record_as=record_as)
        g.target.position.x, g.target.position.y, g.target.position.z = float(x), float(y), float(z)
        g.target.orientation.z, g.target.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        g.value = float(value)
        r = self._action(self._skills[name], g, f'/skills/{name}', timeout)
        return dict(skill=name, success=r.success, failure_code=r.failure_code, message=r.message,
                    sim_duration=r.sim_duration, plan_wall_s=r.plan_wall_s, gripper_width=r.gripper_width)

    def describe(self):
        return self.call(self._describe, DescribeNodes.Request()).nodes_json

    def validate(self, xml):
        r = self.call(self._validate, ValidateTree.Request(tree_xml=xml))
        return r.valid, list(r.errors)

    def execute(self, xml, max_looks, timeout_s):
        # locate_timeout_s must cover three VLM tries of up to 120 s
        ctx = dict(max_looks=max_looks, max_duration_s=float(timeout_s), locate_timeout_s=400.0)
        r = self._action(self._exec, ExecuteTree.Goal(tree_xml=xml, context_json=json.dumps(ctx)), '/bt/execute',
                         timeout_s + 120.0)
        events = json.loads(r.events_json or '[]')
        end = events[-1] if events and events[-1].get('node') == '_run' else {}
        if r.failure_code in INFRA_CODES:
            raise InfraError(f"/bt/execute: {r.failure_code} {end.get('message', '')}")
        return dict(success=r.success, failure_code=r.failure_code, message=end.get('message', ''), events=events)

    def serve_locate(self, handler):
        self._locate_handler = handler

    def status(self, text):
        self._status.publish(String(data=text))


class Referee:
    """Reset and ground truth. Never handed to a policy."""

    def __init__(self, io):
        self.io = io
        self._reset = io.create_client(ResetScene, '/sim/reset', callback_group=io.group)
        self._truth = io.create_client(GetGroundTruth, '/sim/ground_truth', callback_group=io.group)

    def reset(self, scene):
        r = self.io.call(self._reset, ResetScene.Request(scene_json=json.dumps(
            dict(cubes=scene['cubes'], box=scene['box']))), 60.0)
        if not r.success:
            raise InfraError(f'reset failed: {r.message}')

    def truth(self):
        d = json.loads(self.io.call(self._truth, GetGroundTruth.Request()).state_json or '{}')
        if 'in_box' not in d:
            raise InfraError(f'no ground truth: {d}')
        return d


class Ros:
    """with Ros() as io: node spinning in a background thread."""

    def __init__(self, node_cls=RosIO, **kw):
        self.node_cls, self.kw = node_cls, kw

    def __enter__(self):
        rclpy.init()
        self.node = self.node_cls(**self.kw)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        return self.node

    def __exit__(self, *_):
        self.executor.shutdown()
        self.thread.join(timeout=5)
        self.node.destroy_node()
        rclpy.try_shutdown()
