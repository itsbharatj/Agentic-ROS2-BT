"""The real skill server against kinematic fakes of the controllers and the planner. No simulator, no MoveIt."""
import math
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool, Int32  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402

from yam_skills import recording, skill_server as S  # noqa: E402
from yam_skills.kinematics import fk_down, ik_down  # noqa: E402

NAMES = S.ARM + S.FINGERS
CUBE = (0.30, -0.10)


class Cell(Node):
    """Joints follow the last trajectory (cubic between points); the fingers stop on a cube that is in reach."""

    def __init__(self):
        super().__init__('fake_cell')
        self.q = dict(zip(NAMES, S.HOME + [0.0375, 0.0375]))
        self.gen, self.held = {'arm': 0, 'gripper': 0}, False
        g = ReentrantCallbackGroup()
        self.pub = self.create_publisher(JointState, '/joint_states', 20)
        self.create_timer(0.01, self.publish, callback_group=g)
        for part in self.gen:
            ActionServer(self, FollowJointTrajectory, f'/{part}_controller/follow_joint_trajectory', callback_group=g,
                         execute_callback=lambda h, p=part: self.run(p, h), cancel_callback=lambda _h: CancelResponse.ACCEPT)

    def publish(self):
        m = JointState(name=NAMES, position=[float(self.q[n]) for n in NAMES], effort=[float(self.held)] * len(NAMES))
        m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(m)

    def put(self, name, v):
        if name in S.FINGERS:
            x, y, z = fk_down([self.q[n] for n in S.ARM])[:3]
            if v < 0.02 and (self.held or math.hypot(x - CUBE[0], y - CUBE[1]) < 0.01 and z < 0.03):
                self.held, v = True, 0.02
            elif v > 0.03:
                self.held = False
        self.q[name] = v

    def run(self, part, h):
        self.gen[part] += 1
        mine, traj, start = self.gen[part], h.request.trajectory, time.time()
        stamp = traj.header.stamp.sec + traj.header.stamp.nanosec * 1e-9
        start = max(start, stamp)
        times, pts = [0.0], [[self.q[n] for n in traj.joint_names]]
        for p in traj.points:
            times.append(S.seconds(p)), pts.append(list(p.positions))
        while True:
            t = time.time() - start
            if h.is_cancel_requested or self.gen[part] != mine:
                h.canceled() if h.is_cancel_requested else h.abort()
                return FollowJointTrajectory.Result(error_code=-4)
            i = next((k for k, x in enumerate(times) if x > t), None)
            for j, n in enumerate(traj.joint_names):
                if i is None:
                    self.put(n, pts[-1][j])
                elif i > 0:
                    f = (t - times[i - 1]) / (times[i] - times[i - 1])
                    self.put(n, pts[i - 1][j] + f * (pts[i][j] - pts[i - 1][j]))
            if i is None:
                h.succeed()
                return FollowJointTrajectory.Result()
            time.sleep(0.004)


class Watch(Node):
    """The test's view of the fake cell. Times are those of the cell, so a slow test process does not distort them."""

    def __init__(self):
        super().__init__('watch')
        self.log, self.held = [], False
        self.create_subscription(JointState, '/joint_states', self.on_state, 500)
        self.sensor = self.create_publisher(Bool, '/safety/intrusion', 10)

    def on_state(self, m):
        q = dict(zip(m.name, m.position))
        self.held = bool(m.effort[0])
        self.log.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, *fk_down([q[n] for n in S.ARM])[:3], q['joint7'] * 2))


def run_cell():
    """The fake cell in a process of its own: in the test's process it froze for up to 0.2 s whenever the test was busy."""
    rclpy.init()
    ex = MultiThreadedExecutor(4)
    ex.add_node(Cell())
    ex.spin()


def line(start, goal, seconds=0.8, n=40):
    t = JointTrajectory(joint_names=S.ARM)
    for k in range(1, n + 1):
        f = k / n
        t.points.append(JointTrajectoryPoint(
            positions=[a + (3 * f * f - 2 * f ** 3) * (b - a) for a, b in zip(start, goal)],
            velocities=[(6 * f - 6 * f * f) / seconds * (b - a) for a, b in zip(start, goal)],
            time_from_start=Duration(seconds=f * seconds).to_msg()))
    return t


@pytest.fixture(scope='module')
def cell(tmp_path_factory):
    rclpy.init(args=['--ros-args', '-p', 'safety_stop:=true', '-p',
                     f"recordings_dir:={tmp_path_factory.mktemp('rec')}", '-p', 'initial_boxes:=[0.28, 0.30, 0.0, 0.28, -0.27, 0.0]'])
    p = subprocess.Popen([sys.executable, __file__])
    c, s = Watch(), S.SkillServer()
    s.apply_scene = lambda _msg: None
    s.plan_line = lambda q, xyz, yaw, avoid=True: line(q, ik_down(*xyz, yaw), 0.5)
    real = s.plan_joints

    def plan(start, goal):
        if s.fail_plans:
            real(start, goal)  # raises
        return line(start, goal)
    s.plan_joints = plan
    ex = MultiThreadedExecutor(8)
    ex.add_node(c), ex.add_node(s)
    threading.Thread(target=ex.spin, daemon=True).start()
    end = time.time() + 20
    while (len(s.state) < 8 or not s.arm.server_is_ready() or not s.hand.server_is_ready()) and time.time() < end:
        time.sleep(0.02)
    yield c, s
    p.kill()
    p.wait()
    ex.shutdown()
    rclpy.shutdown()


def call(s, name, x=0.0, y=0.0, z=0.02, yaw=0.0, **kw):
    req = S.Skill.Goal(**kw)
    req.target.position.x, req.target.position.y, req.target.position.z = x, y, z
    req.target.orientation.z, req.target.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    h = SimpleNamespace(request=req, is_cancel_requested=False, succeed=lambda: None, abort=lambda: None, canceled=lambda: None)
    return s.execute(name, h)


def with_intrusion(c, f, after=0.4, length=0.8):
    """Runs f with an intrusion `after` seconds into it -> (result, path length of the arm during the intrusion)."""
    span = []

    def intrude():
        time.sleep(after)
        c.sensor.publish(Bool(data=True))
        span.append(time.time())
        time.sleep(length)
        span.append(time.time())
        c.sensor.publish(Bool(data=False))
    t = threading.Thread(target=intrude)
    t.start()
    r = f()
    t.join()
    p = [x[1:4] for x in c.log if span[0] + 0.15 < x[0] < span[1]]
    return r, sum(math.dist(a, b) for a, b in zip(p, p[1:]))


def test_cycle_with_a_stop_in_every_skill(cell):
    c, s = cell
    for name, kw in (('approach', dict(x=CUBE[0], y=CUBE[1])), ('grasp', dict(x=CUBE[0], y=CUBE[1])), ('carry', {}),
                     ('place_at', dict(x=0.28, y=0.30, z=0.12, record_as='drop'))):
        r, moved = with_intrusion(c, lambda: call(s, name, **kw), after=0.3)
        assert r.success, (name, r.failure_code, r.message)
        assert moved < 0.002, (name, moved)
        assert r.sim_duration < 3.0, name
    assert 'not recorded' in r.message and not c.held
    assert s.boxes == [(0.28, 0.30, 0.0), (0.28, -0.27, 0.0)]


@pytest.mark.parametrize('after', [0.4, 0.95], ids=['before_release', 'after_release'])
def test_replay_goes_on_after_a_stop(cell, after):
    c, s = cell
    out = line(s.carry_joints, ik_down(0.28, -0.27, 0.12, 0.0))
    back = line(ik_down(0.28, -0.27, 0.12, 0.0), s.carry_joints)
    q = [s.carry_joints] + [list(p.positions) for p in out.points] + [list(out.points[-1].positions)] * 2 + [list(p.positions) for p in back.points]
    t = [0.0] + [0.02 * k for k in range(1, 41)] + [0.82, 1.15] + \
        [1.15 + 0.02 * k for k in range(1, 41)]
    recording.save(s.recordings_dir, 'r', q, [0.038] * 41 + [0.075] * 42, t, {'box': [0.28, -0.27, 0.0]})
    for name, kw in (('approach', dict(x=CUBE[0], y=CUBE[1])), ('grasp', dict(x=CUBE[0], y=CUBE[1])), ('carry', {})):
        assert call(s, name, **kw).success
    r, moved = with_intrusion(c, lambda: call(s, 'replay', recording='r'), after=after)
    assert r.success, (r.failure_code, r.message)
    assert moved < 0.002
    opened = next(x for x in reversed(c.log) if x[4] < 0.045)
    assert math.dist(opened[1:3], (0.28, -0.27)) < 0.01  # let go over the box, not on the way


def test_injected_plan_failure_is_used_once(cell):
    c, s = cell
    used = []
    c.create_subscription(Int32, '/sim/plan_failed', lambda m: used.append(m.data), 10)
    c.create_publisher(Int32, '/sim/fail_plans', 10)
    s.fail_plans = 1
    assert call(s, 'home').failure_code == 'no_plan'
    assert call(s, 'home').success and s.fail_plans == 0


def test_move_to_can_lift_first(cell):
    c, s = cell
    assert call(s, 'approach', x=CUBE[0], y=CUBE[1]).success and call(s, 'grasp', x=CUBE[0], y=CUBE[1]).success
    n = len(c.log)
    r = call(s, 'move_to', x=0.40, y=-0.10, z=0.15, value=0.12)
    assert r.success and s.held()
    path = [x[1:4] for x in c.log[n:]]
    assert all(math.dist(p[:2], CUBE) < 0.01 for p in path if p[2] < 0.10)
    assert math.dist(path[-1], (0.40, -0.10, 0.15)) < 0.005
    assert call(s, 'home').success


if __name__ == '__main__':
    run_cell()
