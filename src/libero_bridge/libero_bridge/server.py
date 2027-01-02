"""ROS side of the LIBERO cell: the contract's skill servers, cameras, TF, reset and scoring around one simulator process.

Simulated time stands still between skills, so a slow VLM does not change the scene. It advances with every LIBERO action.
Object poses are only used by /sim/ground_truth (scorer) and never by a skill.
"""
import json
import math
import threading
from pathlib import Path

import rclpy
from agentic_bt_interfaces.action import Skill
from agentic_bt_interfaces.srv import GetGroundTruth, ResetScene
from geometry_msgs.msg import TransformStamped
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from .sim_client import SimClient, SimError
from .skills import DT, NAMES, Arm

CAMERAS = {'overhead': 'robot0_eye_in_hand', 'front': 'agentview'}  # LIBERO's two standard policy cameras
VIDEO = ('agentview', 640, 480)
VIDEO_EVERY = 2                                                   # steps: 10 frames per simulated second


class Bridge(Node):
    def __init__(self):
        super().__init__('libero_bridge')
        p = lambda n, d: self.declare_parameter(n, d).value
        options = [('--suite', p('suite', '')), ('--env-class', p('env_class', '')), ('--assets', p('assets', ''))]
        self.sim = SimClient(p('sim_script', ''), p('sim_python', ''), p('libero_root', ''), [x for o in options if o[1] for x in o])
        rec = p('recordings_dir', 'recordings')
        Path(rec).mkdir(parents=True, exist_ok=True)
        self.goal, self.t = None, 0.0
        self.lock = threading.RLock()  # one skill, reset or look at a time
        self.arm = Arm(lambda a: self.sim.call('step', action=a)[0], rec, self.after_step,
                       lambda: self.goal is not None and self.goal.is_cancel_requested)
        cb = ReentrantCallbackGroup()
        self.clock = self.create_publisher(Clock, '/clock', 10)
        self.joints = self.create_publisher(JointState, '/joint_states', 10)
        self.tf = self.create_publisher(TFMessage, '/tf', 100)
        self.images = {n: self.create_publisher(Image, f'/{n}/image', 2) for n in CAMERAS}
        self.infos = {n: self.create_publisher(CameraInfo, f'/{n}/camera_info', 2) for n in CAMERAS}
        self.scene_cam = self.create_publisher(Image, '/scene_cam/image', 20)
        self.load(0, 0)
        self.create_service(ResetScene, '/sim/reset', self.on_reset, callback_group=cb)
        self.create_service(GetGroundTruth, '/sim/ground_truth', self.on_truth, callback_group=cb)
        self.finished = {}  # goal id -> result of the last skills, see LiberoIO._result
        self.create_service(Trigger, '/sim/finished', self.on_finished, callback_group=cb)
        for name in ('look', 'robot', 'settle'):
            self.create_service(Trigger, f'/sim/{name}', lambda _q, r, f=getattr(self, name): self.trigger(f, r), callback_group=cb)
        self.servers = [ActionServer(self, Skill, f'/skills/{n}', callback_group=cb, execute_callback=lambda h, n=n: self.execute(n, h),
                                     cancel_callback=lambda _h: CancelResponse.ACCEPT) for n in NAMES]
        self.get_logger().info(f'LIBERO cell ready, recordings in {rec}')

    # ---- state out
    def stamp(self):
        return Time(nanoseconds=round(self.t * 1e9)).to_msg()

    def after_step(self, s):
        self.t += DT
        self.publish_state(s)
        if round(self.t / DT) % VIDEO_EVERY == 0 and self.scene_cam.get_subscription_count():
            cam, w, h = VIDEO
            info, raw = self.sim.call('render', camera=cam, width=w, height=h)
            self.scene_cam.publish(self.image_msg(info, raw, 'scene_cam'))

    def publish_state(self, s):
        now = self.stamp()
        self.clock.publish(Clock(clock=now))
        self.joints.publish(JointState(header=self.header('world'), name=[f'panda_joint{i}' for i in range(1, 8)] +
                                       ['panda_finger_joint1', 'panda_finger_joint2'], position=s['joints'] + s['fingers']))
        t = TransformStamped(header=self.header('world'), child_frame_id='tcp')
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = s['tip']
        # contract: the tcp x axis is the finger opening axis, the tool points down
        a = self.arm.tip()[3] + math.pi / 2
        t.transform.rotation.x, t.transform.rotation.y = math.cos(a / 2), math.sin(a / 2)
        t.transform.rotation.z = t.transform.rotation.w = 0.0
        self.tf.publish(TFMessage(transforms=[t]))

    def header(self, frame):
        return Header(stamp=self.stamp(), frame_id=frame)

    def image_msg(self, info, raw, frame):
        m = Image(header=self.header(frame), height=info['height'], width=info['width'], encoding='rgb8', step=3 * info['width'])
        m.data = raw
        return m

    # ---- services
    def trigger(self, fn, res):
        try:
            with self.lock:
                res.message = json.dumps(fn())
            res.success = True
        except Exception as e:
            self.get_logger().error(f'{fn.__name__}: {e!r}')
            res.message = repr(e)
        return res

    def on_finished(self, _q, res):
        res.success, res.message = True, json.dumps(self.finished)
        return res

    def robot(self):
        return dict(tip=self.arm.tip(), width=self.arm.s['width'], t=self.t)

    def settle(self):
        """One second of standing still."""
        self.arm.hold(round(1.0 / DT))
        return self.robot()

    def look(self):
        """Take both pictures now. The reply holds their stamp and the calibration (the wrist camera's from the hand pose)."""
        self.arm.hold(1)  # gives the pictures a new time stamp
        cams = {}
        for name, cam in CAMERAS.items():
            info, raw = self.sim.call('view', camera=cam)
            f, cx, cy = info['f'], info['cx'], info['cy']
            self.infos[name].publish(CameraInfo(header=self.header(name), width=info['width'], height=info['height'], k=[f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]))
            self.images[name].publish(self.image_msg(info, raw, name))
            cams[name] = info
        s = self.stamp()
        return dict(self.robot(), cameras=cams, stamp=[s.sec, s.nanosec], instruction=info['instruction'])

    def load(self, task, init, **files):
        self.arm.reset(self.sim.call('load', task=task, init=init, **files)[0])
        # the policies start with the arm out of the way and the wrist camera looking at the scene
        r = self.arm.run('home')
        if not r['success']:
            raise SimError(f"home after the reset: {r['message']}")
        self.arm.reset(self.sim.call('begin')[0])

    def on_reset(self, q, res):
        try:
            d = json.loads(q.scene_json)
            with self.lock:
                self.load(int(d['task']), int(d['init']), **{k: d[k] for k in ('bddl', 'init_file', 'env_class') if d.get(k)})
            res.success, res.message = True, 'ok'
        except Exception as e:
            self.get_logger().error(f'reset: {e!r}')
            res.success, res.message = False, repr(e)
        return res

    def on_truth(self, _q, res):
        with self.lock:
            d = self.sim.call('truth')[0]
        o, target = d['objects'], d['target']
        w, x, y, z = o['basket'][3:]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        yaw = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
        res.state_json = json.dumps(dict(cubes={target: o[target][:3]}, box=[*o['basket'][:2], yaw],
                                         in_box=[target] if d['success'] else [], control_steps=d['steps'], extents=d['extents'],
                                         first_success=d['first_success'], fault=d['fault'], disturbance=d.get('disturbance'),
                                         others={k: v[:3] for k, v in o.items() if k not in (target, 'basket')}))
        return res

    # ---- skills
    def execute(self, name, handle):
        g, res = handle.request, Skill.Result()
        p, o = g.target.position, g.target.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        with self.lock:
            self.goal = handle
            try:
                r = self.arm.run(name, (p.x, p.y, p.z, yaw), g.value, g.recording, g.record_as)
            except Exception as e:  # a bug or a dead simulator must not look like success
                self.get_logger().error(f'{name}: {e!r}')
                r = dict(success=False, failure_code='aborted', message=repr(e), sim_duration=0.0, plan_wall_s=0.0, gripper_width=0.0)
            finally:
                self.goal = None
        for k, v in r.items():
            setattr(res, k, v)
        self.finished = dict(list(self.finished.items())[-4:] + [(bytes(handle.goal_id.uuid).hex(), r)])
        self.get_logger().info(f"{name}: {'ok' if r['success'] else r['failure_code']} ({r['message']}) sim {r['sim_duration']:.2f}s "
                               f"width {r['gripper_width']:.3f}")
        if handle.is_cancel_requested:
            handle.canceled()
        elif r['success']:
            handle.succeed()
        else:
            handle.abort()
        return res


def main():
    rclpy.init()
    node = Bridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.sim.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
