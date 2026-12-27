"""Skill action servers for the YAM arm. See docs/CONTRACT.md for the interface.

Everything here works from joint states, the goal and the known cell layout. It never subscribes to simulator poses.
Time inside the skills is the stamp of /joint_states (simulation time).
"""
import math
import threading
import time

import rclpy
from agentic_bt_interfaces.action import Skill
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetMotionPlan
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Int32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import recording, scene
from .kinematics import LIMITS, fk_down, ik_down, wrap

ARM = [f'joint{i}' for i in range(1, 7)]
FINGERS = ['joint7', 'joint8']
MAX_SPEED = [2.0, 2.0, 2.0, 3.0, 3.0, 3.0]        # rad/s, as in yam_description/config/joint_limits.yaml
HOME = [0.0, 0.35, 0.5, -1.2, 0.0, 0.0]
CARRY_POSE = (0.28, 0.05, 0.20, 0.0)
WORKSPACE = ((0.10, 0.50), (-0.40, 0.45), (0.012, 0.40))
OPEN = 0.075                                      # leaves room next to a cube 0.09 away
APPROACH = 0.10
RIM = 0.08                                        # releases above this height are drops into the box
SAFE_Z = 0.10                                     # sideways moves start from at least this height
SQUEEZE = 0.002                                   # hold target below the measured width; force is capped by the joint limit
HELD = (0.030, 0.052)
RESUME_S = 0.4                                    # time to get back to speed after a safety stop
NAMES = ('home', 'approach', 'grasp', 'carry', 'place_at', 'replay', 'move_to', 'set_gripper')


class SkillError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class Run:
    """Bookkeeping of one goal: planning time (wall), planning and safety-stop time (sim), and cancel state."""

    def __init__(self, handle):
        self.handle, self.plan_wall, self.planning_sim = handle, 0.0, 0.0
        self.paused = False                       # stood still for a safety stop at least once


class SkillServer(Node):
    def __init__(self):
        super().__init__('skill_server')
        self.recordings_dir = self.declare_parameter('recordings_dir', 'recordings').value
        self.vel = self.declare_parameter('velocity_scaling', 0.8).value
        self.acc = self.declare_parameter('acceleration_scaling', 0.8).value
        self.line_speed = self.declare_parameter('line_speed', 0.20).value
        box = self.declare_parameter('initial_box', [0.30, 0.27, 0.0]).value
        # x, y, yaw of every box, one after the other; for cells with more than one
        boxes = self.declare_parameter('initial_boxes', [float(v) for v in box]).value
        # Stop the arm by itself during an intrusion and go on afterwards, below any policy. Simulation only: on a real
        # robot this belongs in certified safety hardware, not in this node.
        self.safety_stop = self.declare_parameter('safety_stop', False).value
        cb = ReentrantCallbackGroup()
        self.state, self.sim_now, self.fresh = {}, 0.0, threading.Condition()
        self.samples = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20, callback_group=MutuallyExclusiveCallbackGroup())
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', callback_group=cb)
        self.hand = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory', callback_group=cb)
        self.plan_srv = self.create_client(GetMotionPlan, '/plan_kinematic_path', callback_group=cb)
        self.line_srv = self.create_client(GetCartesianPath, '/compute_cartesian_path', callback_group=cb)
        self.scene_srv = self.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=cb)
        self.boxes = [tuple(boxes[i:i + 3]) for i in range(0, len(boxes) - 2, 3)]
        self.scene_ready, self.stale_boxes = False, []
        self.add_on_set_parameters_callback(self.on_parameters)
        self.intrusion = False
        if self.safety_stop:
            self.create_subscription(Bool, '/safety/intrusion', lambda m: setattr(self, 'intrusion', m.data), 10,
                                     callback_group=MutuallyExclusiveCallbackGroup())
        # Test equipment: the next n joint-space plans fail. Each one used is reported.
        self.fail_plans = 0
        self.create_subscription(Int32, '/sim/fail_plans', lambda m: setattr(self, 'fail_plans', m.data), 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.failed_plan = self.create_publisher(Int32, '/sim/plan_failed', 10)
        self.holding = False                      # a cube was detected between the fingers
        self.attached = False                     # the planner's hand carries a cube
        self.opening_cmd = OPEN                   # last commanded opening
        self.lock = threading.Lock()              # one skill at a time
        self.run = None                           # the goal being executed
        self.carry_joints = ik_down(*CARRY_POSE)
        self.servers = [ActionServer(self, Skill, f'/skills/{n}', callback_group=cb,
                                     execute_callback=lambda h, n=n: self.execute(n, h),
                                     cancel_callback=lambda _h: CancelResponse.ACCEPT) for n in NAMES]
        self.get_logger().info(f'skills ready, recordings in {self.recordings_dir}')

    # ---- state -------------------------------------------------------------------------------------------------

    def on_joints(self, msg):
        with self.fresh:
            for n, p in zip(msg.name, msg.position):
                self.state[n] = p
            self.sim_now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.samples is not None and (not self.samples or self.sim_now - self.samples[-1][0] >= 0.0195):
                self.samples.append((self.sim_now, self.joints(), self.opening_cmd))
            self.fresh.notify_all()

    def joints(self):
        return [self.state[n] for n in ARM]

    def width(self):
        return sum(self.state[n] for n in FINGERS)

    def held(self):
        """The fingers are kept apart by something cube-sized, i.e. they have not reached the hold target."""
        w = self.width()
        return self.holding and HELD[0] < w < HELD[1] and w > self.opening_cmd + 0.4 * SQUEEZE

    def sleep_sim(self, run, seconds):
        end, wall = self.sim_now + seconds, time.monotonic() + 10 * seconds + 5
        while self.sim_now < end:
            with self.fresh:
                self.fresh.wait(0.1)
            self.check_cancel(run)
            if time.monotonic() > wall:
                raise SkillError('timeout', 'simulation time is not advancing')

    @staticmethod
    def check_cancel(run):
        if run.handle.is_cancel_requested:
            raise SkillError('aborted', 'cancelled')

    @staticmethod
    def wait(future, timeout, what, run=None):
        """Wait for an answer. With run given the wait ends early on cancel; only for calls that move nothing."""
        done, end = threading.Event(), time.monotonic() + timeout
        future.add_done_callback(lambda _f: done.set())
        while not done.wait(0.02):
            if run:
                SkillServer.check_cancel(run)
            if time.monotonic() > end:
                raise SkillError('timeout', f'no answer from {what}')
        return future.result()

    # ---- planning ----------------------------------------------------------------------------------------------

    def apply_scene(self, msg):
        if not self.scene_srv.wait_for_service(timeout_sec=20):
            raise SkillError('timeout', 'move_group is not running')
        if not self.wait(self.scene_srv.call_async(ApplyPlanningScene.Request(scene=msg)), 10, 'move_group').success:
            raise SkillError('no_plan', 'planning scene update was refused')

    def set_box(self, x, y, yaw):
        """The box nearest to this place is here now."""
        i = min(range(len(self.boxes)), key=lambda k: math.dist(self.boxes[k][:2], (x, y)))
        self.boxes[i] = (x, y, yaw)
        self.apply_scene(scene.world_scene([self.box_object(i)]))

    def on_parameters(self, params):
        """initial_boxes may change between episodes (another cell layout). The planner learns it before the next skill."""
        for p in params:
            if p.name == 'initial_boxes':
                v = list(p.value)
                if not v or len(v) % 3:
                    return SetParametersResult(successful=False, reason='needs x, y, yaw for each box')
                self.stale_boxes = [self.box_name(i) for i in range(len(self.boxes))]
                self.boxes, self.scene_ready = [tuple(v[i:i + 3]) for i in range(0, len(v), 3)], False
        return SetParametersResult(successful=True)

    @staticmethod
    def box_name(i):
        return 'box' if i == 0 else f'box{i + 1}'

    def box_object(self, i):
        return scene.box_object(*self.boxes[i], name=self.box_name(i))

    def attach(self, below_tcp):
        self.apply_scene(scene.held_scene(below_tcp))
        self.attached = True

    def detach(self):
        """Take the cube off the planner's hand. MoveIt refuses to remove what is not there, hence the flag."""
        if self.attached:
            for msg in scene.release_scenes():
                self.apply_scene(msg)
            self.attached = False

    def start_state(self, q):
        s = RobotState(is_diff=True)
        s.joint_state.name, s.joint_state.position = ARM + FINGERS, list(q) + [self.state[n] for n in FINGERS]
        return s

    def plan_joints(self, start, goal):
        """Collision-checked joint move: Pilz PTP first (short and repeatable), RRTConnect if that is blocked."""
        if self.fail_plans > 0:
            self.fail_plans -= 1
            self.failed_plan.publish(Int32(data=1))
            raise SkillError('no_plan', 'no collision-free path (MoveIt code 99999)')
        req = GetMotionPlan.Request()
        r = req.motion_plan_request
        r.group_name, r.start_state = 'arm', self.start_state(start)
        r.max_velocity_scaling_factor, r.max_acceleration_scaling_factor = self.vel, self.acc
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4, tolerance_below=1e-4, weight=1.0)
            for n, v in zip(ARM, goal)])]
        code = None
        for pipeline, planner, tries in (('pilz_industrial_motion_planner', 'PTP', 1), ('ompl', 'RRTConnect', 4)):
            r.pipeline_id, r.planner_id, r.num_planning_attempts, r.allowed_planning_time = pipeline, planner, tries, 2.0
            res = self.wait(self.plan_srv.call_async(req), 20, 'move_group', self.run).motion_plan_response
            code = res.error_code.val
            if code == MoveItErrorCodes.SUCCESS and res.trajectory.joint_trajectory.points:
                return res.trajectory.joint_trajectory
        raise SkillError('no_plan', f'no collision-free path (MoveIt code {code})')

    def plan_line(self, start, xyz, yaw, avoid=True):
        """Straight-line fingertip move, tool down."""
        req = GetCartesianPath.Request(group_name='arm', link_name='tcp', max_step=0.005, revolute_jump_threshold=0.5,
                                       avoid_collisions=avoid, start_state=self.start_state(start),
                                       max_velocity_scaling_factor=self.vel, max_acceleration_scaling_factor=self.acc,
                                       cartesian_speed_limited_link='tcp', max_cartesian_speed=self.line_speed)
        req.header.frame_id = 'world'
        p = Pose()
        p.position.x, p.position.y, p.position.z = map(float, xyz)
        # tool-down orientation: yaw 0 has the fingers opening along world y
        s, c, k = math.sin(yaw / 2), math.cos(yaw / 2), math.sqrt(0.5)
        p.orientation.x, p.orientation.y = k * (c + s), k * (s - c)
        p.orientation.z = p.orientation.w = 0.0
        req.waypoints = [p]
        res = self.wait(self.line_srv.call_async(req), 20, 'move_group', self.run)
        if res.fraction < 0.995 or not res.solution.joint_trajectory.points:
            raise SkillError('no_plan', f'straight move blocked or out of reach ({100 * max(res.fraction, 0):.0f}% possible)')
        return res.solution.joint_trajectory

    def planning(self, run):
        return _Planning(self, run)

    # ---- execution ---------------------------------------------------------------------------------------------

    def follow(self, run, client, traj, what):
        """Run a trajectory on a controller and wait for it. Returns nothing, raises on failure."""
        goal = FollowJointTrajectory.Goal(trajectory=traj)
        handle = self.wait(client.send_goal_async(goal), 5, what)
        if not handle.accepted:
            raise SkillError('aborted', f'{what} refused the trajectory')
        t = traj.points[-1].time_from_start
        self.await_handle(run, handle, t.sec + t.nanosec * 1e-9, what)

    def await_handle(self, run, handle, duration, what, also=()):
        """Wait for a controller goal. On cancel or timeout stop it, and the goals in `also`, before returning."""
        fut, done = handle.get_result_async(), threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        end, wall = self.sim_now + duration + 3.0, time.monotonic() + 10 * duration + 20
        while not done.wait(0.01):
            if run.handle.is_cancel_requested or self.sim_now > end or time.monotonic() > wall:
                self.stop([handle, *also])
                done.wait(1.0)
                self.check_cancel(run)
                raise SkillError('timeout', f'{what} did not finish in time')
        r = fut.result().result
        if r.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.stop(also)
            raise SkillError('aborted', f'{what}: error {r.error_code} {r.error_string}')

    def stop(self, handles):
        """Cancel controller goals; the controllers hold position. Keeps the squeeze on a held cube."""
        for h in handles:
            h.cancel_goal_async()
        if self.holding:
            goal = FollowJointTrajectory.Goal(trajectory=finger_trajectory([self.opening_cmd], [0.1]))
            time.sleep(0.05)
            self.hand.send_goal_async(goal)

    def move(self, run, traj):
        self.check_cancel(run)
        traj.header.stamp = Time().to_msg()
        if self.safety_stop:
            self.play_guarded(run, traj)
        else:
            self.follow(run, self.arm, traj, 'arm controller')

    # ---- safety stop below the policies --------------------------------------------------------------------------

    def wait_clear(self, run):
        """Hold still until the area is clear. Not counted as motion."""
        t0 = self.sim_now
        while self.intrusion:
            run.paused = True
            with self.fresh:
                self.fresh.wait(0.02)
            self.check_cancel(run)
        run.planning_sim += self.sim_now - t0

    def play_guarded(self, run, arm, hand=None, t_open=None):
        """Run a trajectory (with the fingers on the same clock, if given); on intrusion stop both controllers, wait, and
        run the rest. Returns whether a cube was held just before the fingers opened (None if they do not)."""
        held = None
        while True:
            self.wait_clear(run)
            t0 = self.sim_now + 0.05
            stamp, handles = Time(nanoseconds=int(t0 * 1e9)).to_msg(), []
            for client, traj, what in ((self.hand, hand, 'gripper controller'), (self.arm, arm, 'arm controller')):
                if traj is not None:
                    traj.header.stamp = stamp
                    handles.append(self.wait(client.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj)), 5, what))
            if not all(h.accepted for h in handles):
                self.stop([h for h in handles if h.accepted])
                raise SkillError('aborted', 'a controller refused the trajectory')
            fut, done = handles[-1].get_result_async(), threading.Event()
            fut.add_done_callback(lambda _f, d=done: d.set())
            end, wall = t0 + seconds(arm.points[-1]) + 3.0, time.monotonic() + 10 * seconds(arm.points[-1]) + 20
            while not done.wait(0.005):
                if t_open is not None and self.sim_now >= t0 + t_open - 0.02:
                    held, t_open = self.held(), None
                    self.holding, self.opening_cmd = False, 2 * hand.points[-1].positions[0]
                if run.handle.is_cancel_requested or self.sim_now > end or time.monotonic() > wall:
                    self.stop(handles)
                    done.wait(1.0)
                    self.check_cancel(run)
                    raise SkillError('timeout', 'arm controller did not finish in time')
                if self.intrusion:
                    break
            else:
                r = fut.result().result
                if r.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
                    raise SkillError('aborted', f'arm controller: error {r.error_code} {r.error_string}')
                return held
            ran, run.paused = max(0.0, self.sim_now - t0), True
            self.stop(handles)
            done.wait(1.0)
            arm = rest_of(arm, ran)
            if hand is not None:
                hand = finger_trajectory([2 * hand.points[-1].positions[0]], [0.27]) if t_open is None else \
                    shifted(hand, ran - RESUME_S / 2)
                t_open = None if t_open is None else t_open - ran + RESUME_S / 2

    def grip(self, run, opening, seconds):
        self.opening_cmd = float(opening)
        self.follow(run, self.hand, finger_trajectory([opening], [seconds]), 'gripper controller')

    def open_hand(self, run, opening=OPEN):
        """Open. Returns once the fingers have moved."""
        self.holding = False
        if abs(self.width() - opening) > 0.002:
            self.grip(run, opening, max(0.25, abs(self.width() - opening) / 0.16))
            self.sleep_sim(run, 0.1)
        self.opening_cmd = opening
        self.detach()

    def try_open(self, run):
        try:
            self.open_hand(run)
        except SkillError as e:
            self.get_logger().warning(f'could not open the gripper: {e}')

    def close_hand(self, run, opening=0.0):
        """Close with limited force; if a cube-sized thing stops the fingers, keep a small squeeze on it."""
        self.grip(run, opening, max(0.25, (self.width() - opening) / 0.12))
        self.sleep_sim(run, 0.15)
        w = self.width()
        if HELD[0] < w < HELD[1] and w > opening + 0.003:
            self.grip(run, w - SQUEEZE, 0.1)
            self.holding = True
            z = fk_down(self.joints())[2]
            self.attach(max(-0.02, min(0.02, z - 0.02 - 0.001)) if z < 0.045 else 0.0)
        return self.holding

    # ---- skills ------------------------------------------------------------------------------------------------

    def execute(self, name, handle):
        res, run = Skill.Result(), Run(handle)
        while not self.lock.acquire(timeout=0.05):
            if handle.is_cancel_requested:        # cancelled while queued behind another skill
                res.failure_code, res.message, res.gripper_width = 'aborted', 'cancelled', self.width()
                handle.canceled()
                return res
        try:
            self.run, t0 = run, self.sim_now
            try:
                self.check_cancel(run)
                if any(n not in self.state for n in ARM + FINGERS):
                    raise SkillError('timeout', 'no joint states yet')
                if not self.scene_ready:
                    with self.planning(run):
                        new = [self.box_name(i) for i in range(len(self.boxes))]
                        gone = [n for n in self.stale_boxes if n not in new]
                        if gone:
                            self.apply_scene(scene.world_scene([CollisionObject(id=n, operation=CollisionObject.REMOVE) for n in gone]))
                        self.stale_boxes = []
                        self.apply_scene(scene.world_scene(scene.cell_objects() + [self.box_object(i) for i in range(len(self.boxes))]))
                    self.scene_ready = True
                res.message = getattr(self, 'do_' + name)(run, handle.request) or 'ok'
                res.success = True
            except SkillError as e:
                res.failure_code, res.message = e.code, str(e)
                if e.code == 'dropped':           # nothing between the fingers: open, so gripper_width says so too
                    self.try_open(run)
            except Exception as e:  # a bug must not take the server down or look like success
                self.get_logger().error(f'{name}: {e!r}')
                res.failure_code, res.message = 'aborted', repr(e)
            self.samples = None
            res.sim_duration = max(0.0, self.sim_now - t0 - run.planning_sim)
            res.plan_wall_s = run.plan_wall
            res.gripper_width = self.width() if FINGERS[0] in self.state else 0.0
        finally:
            self.run = None
            self.lock.release()
        self.get_logger().info(f'{name}: {"ok" if res.success else res.failure_code} ({res.message}) '
                               f'sim {res.sim_duration:.2f}s plan {res.plan_wall_s:.2f}s width {res.gripper_width:.4f}')
        if handle.is_cancel_requested:
            handle.canceled()
        elif res.success:
            handle.succeed()
        else:
            handle.abort()
        return res

    @staticmethod
    def target(req):
        p, o = req.target.position, req.target.orientation
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)) if (o.w or o.z or o.x or o.y) else 0.0
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, yaw)):
            raise SkillError('no_plan', 'target is not a number')
        for v, (lo, hi), axis in zip((p.x, p.y, p.z), WORKSPACE, 'xyz'):
            if not lo <= v <= hi:
                raise SkillError('no_plan', f'target {axis}={v:.3f} is outside the workspace [{lo}, {hi}]')
        return p.x, p.y, p.z, yaw

    def raised(self, run, floor=SAFE_Z):
        """Joints to start a sideways move from, and the straight lift that gets there (or None)."""
        q = self.joints()
        x, y, z, yaw, tilt = fk_down(q)
        if tilt > 0.05 or z >= floor - 0.005:
            return q, None
        try:
            t = self.plan_line(q, (x, y, floor), yaw)
        except SkillError:                        # e.g. already touching something: still get out upwards
            t = self.plan_line(q, (x, y, floor), yaw, avoid=False)
        return list(t.points[-1].positions), t

    def do_home(self, run, _req):
        self.open_hand(run)
        with self.planning(run):
            q, lift = self.raised(run)
            path = self.plan_joints(q, HOME) if max(abs(a - b) for a, b in zip(q, HOME)) > 0.005 else None
        for t in (lift, path):
            if t:
                self.move(run, t)

    def do_approach(self, run, req):
        x, y, z, yaw = self.target(req)
        self.open_hand(run)
        with self.planning(run):
            q, lift = self.raised(run)
            # yaw is kept modulo 180 degrees: the caller picks the finger axis to stay clear of neighbouring cubes
            goal = ik_down(x, y, z + APPROACH, yaw)
            if goal is None:
                raise SkillError('no_plan', f'({x:.3f}, {y:.3f}, {z + APPROACH:.3f}) yaw {yaw:.2f} is out of reach')
            self.plan_line(goal, (x, y, z), fk_down(goal)[3])      # is the way down free as well?
            path = self.plan_joints(q, goal)
        for t in (lift, path):
            if t:
                self.move(run, t)

    def do_grasp(self, run, req):
        x, y, z, yaw = self.target(req)
        q = self.joints()
        px, py, pz, now, tilt = fk_down(q)
        if tilt > 0.05 or math.hypot(px - x, py - y) > 0.03 or pz < z - 0.005:
            raise SkillError('bad_start', 'the gripper is not above the target; approach first')
        turn = wrap(2 * (yaw - now)) / 2          # to the requested yaw, modulo 180 degrees
        if self.width() < OPEN - 0.01:
            self.open_hand(run)
        with self.planning(run):
            down = self.plan_line(q, (x, y, z), now + turn)
        self.move(run, down)
        if not self.close_hand(run):
            w = self.width()
            self.open_hand(run)
            with self.planning(run):
                _, up = self.raised(run)
            if up:
                self.move(run, up)
            raise SkillError('missed_grasp', f'fingers closed to {w:.3f} m, no cube between them; opened and lifted again')

    def do_carry(self, run, _req):
        if not self.held():
            raise SkillError('dropped', 'nothing is held')
        with self.planning(run):
            q, lift = self.raised(run, 0.12)
            path = self.plan_joints(q, self.carry_joints)
        if lift:
            self.move(run, lift)
            if not self.held():
                raise SkillError('dropped', 'the cube was lost while lifting')
        self.move(run, path)
        if not self.held():
            raise SkillError('dropped', 'the cube was lost on the way to the carry pose')

    def do_place_at(self, run, req):
        x, y, z, yaw = self.target(req)
        if req.record_as:
            try:
                recording.path_for(self.recordings_dir, req.record_as)
            except ValueError as e:
                raise SkillError('no_recording', str(e)) from e
        if not self.held():
            raise SkillError('dropped', 'nothing is held')
        turn = wrap(2 * yaw) / 2                  # the gripper looks the same half a turn on
        # Normal use starts at the carry pose. From anywhere else this is a put-back after a failed carry: go straight
        # to the target, do not touch the planner's idea of the box, and never record.
        from_carry = max(abs(a - b) for a, b in zip(self.joints(), self.carry_joints)) < 0.02
        record = bool(req.record_as) and from_carry
        with self.planning(run):
            if from_carry and z >= RIM:
                self.set_box(x, y, turn)
            q, lift = (self.carry_joints, None) if from_carry else self.raised(run, 0.12)
            above = max(z, 0.12)
            goal = ik_down(x, y, above, turn)
            if goal is None:
                raise SkillError('no_plan', f'({x:.3f}, {y:.3f}, {above:.3f}) is out of reach')
            # everything is planned before the first move, so the recording has no planning pauses
            legs, back = [t for t in (lift, self.plan_joints(q, goal)) if t], []
            if above > z + 0.002:
                legs.append(self.plan_line(goal, (x, y, z), fk_down(goal)[3]))
                low = list(legs[-1].points[-1].positions)
                back.append(self.plan_line(low, (x, y, above), fk_down(goal)[3]))
                goal = list(back[-1].points[-1].positions)
            back.append(self.plan_joints(goal, self.carry_joints))
        if record:
            self.samples = []
        for t in legs:
            self.move(run, t)
        held = self.held()
        self.sleep_sim(run, 0.05)
        self.holding = False
        self.grip(run, OPEN, 0.25)
        self.sleep_sim(run, 0.1)
        opened = self.width() > OPEN - 0.01
        for t in back:
            self.move(run, t)
        samples, self.samples = self.samples, None
        self.detach()
        if not held:
            raise SkillError('dropped', 'the cube was lost before the release point')
        if not opened:
            raise SkillError('place_failed', 'the gripper did not open')
        if record and run.paused:
            return 'placed; not recorded because of a safety stop'
        if req.record_as and not record:
            return 'placed; not recorded because the arm did not start at the carry pose'
        if record:
            t0 = samples[0][0]
            path = recording.save(self.recordings_dir, req.record_as, [s[1] for s in samples], [s[2] for s in samples],
                                  [s[0] - t0 for s in samples], {'box': [round(x, 4), round(y, 4), round(turn, 4)]})
            return f'recorded {path}'

    def do_replay(self, run, req):
        with self.planning(run):
            try:
                rec = recording.load(self.recordings_dir, req.recording, LIMITS, MAX_SPEED)
            except FileNotFoundError:
                raise SkillError('no_recording', f'no recording {req.recording!r} in {self.recordings_dir}') from None
            except (ValueError, OSError) as e:
                raise SkillError('no_recording', str(e)) from e
        joints, gripper, times = rec['joints'], rec['gripper'], rec['times']
        off = max(abs(a - b) for a, b in zip(self.joints(), joints[0]))
        if off > 0.05:
            raise SkillError('bad_start', f'the arm is {off:.2f} rad from the start of the recording')
        carries = gripper[0] < HELD[1]
        if carries and not self.held():
            raise SkillError('dropped', 'nothing is held')
        opens = next((i for i, g in enumerate(gripper) if g > gripper[0] + 0.005), None)
        # both controllers get the whole segment with one common start time
        start = Time(nanoseconds=int((self.sim_now + 0.05) * 1e9)).to_msg()
        arm = JointTrajectory(joint_names=ARM)
        for i, (q, t) in enumerate(zip(joints, times)):
            a, b = max(i - 1, 0), min(i + 1, len(times) - 1)
            v = [0.0] * 6 if i in (0, len(times) - 1) else [(n - m) / (times[b] - times[a]) for m, n in zip(joints[a], joints[b])]
            arm.points.append(JointTrajectoryPoint(positions=q, velocities=v, time_from_start=Duration(seconds=t + 0.02).to_msg()))
        arm.header.stamp = start
        if self.safety_stop:
            g = None
            if opens is not None:
                g = finger_trajectory([gripper[0], gripper[opens]], [max(times[opens], 0.01) + 0.02, times[opens] + 0.27])
            held = self.play_guarded(run, arm, g, None if opens is None else times[opens])
            return self.after_replay(run, gripper, opens, carries, held if opens is not None else True)
        handles = []
        if opens is not None:
            # the recording holds the commanded target, which steps at the command; the fingers take 0.25 s, as when recorded
            g = finger_trajectory([gripper[0], gripper[opens]], [max(times[opens], 0.01) + 0.02, times[opens] + 0.27])
            g.header.stamp = start
            handles.append((self.wait(self.hand.send_goal_async(FollowJointTrajectory.Goal(trajectory=g)), 5, 'gripper controller'),
                            'gripper controller'))
        handles.append((self.wait(self.arm.send_goal_async(FollowJointTrajectory.Goal(trajectory=arm)), 5, 'arm controller'), 'arm controller'))
        if not all(h.accepted for h, _ in handles):
            for h, _ in handles:
                if h.accepted:
                    h.cancel_goal_async()
            raise SkillError('aborted', 'a controller refused the recording')
        held = True
        if opens is not None:
            self.sleep_or_cancel(run, times[opens] - 0.02, handles)
            held = self.held()
            self.holding, self.opening_cmd = False, gripper[-1]
        for h, what in handles:
            self.await_handle(run, h, times[-1] + 0.2, what, also=[o for o, _ in handles if o is not h])
        self.after_replay(run, gripper, opens, carries, held)

    def after_replay(self, run, gripper, opens, carries, held):
        if opens is not None:
            self.detach()
        if carries and not held:
            raise SkillError('dropped', 'the cube was lost before the release point')
        if opens is not None and self.width() < gripper[-1] - 0.01:
            raise SkillError('place_failed', 'the gripper did not open')

    def sleep_or_cancel(self, run, seconds, handles):
        try:
            self.sleep_sim(run, seconds)
        except SkillError:
            self.stop([h for h, _ in handles])
            raise

    def do_move_to(self, run, req):
        x, y, z, yaw = self.target(req)
        with self.planning(run):
            # value > 0: lift straight up to that height first
            q, lift = self.raised(run, req.value) if req.value > 0 else (self.joints(), None)
            now, tilt = fk_down(q)[3:]
            path = None
            if tilt < 0.05:                       # from a tool-down pose: straight line
                turn = wrap(2 * (yaw - now)) / 2
                try:
                    path = self.plan_line(q, (x, y, z), now + turn)
                except SkillError:
                    pass
            if path is None:
                goal = ik_down(x, y, z, yaw, near_q6=q[5])
                if goal is None:
                    raise SkillError('no_plan', f'({x:.3f}, {y:.3f}, {z:.3f}) is out of reach')
                path = self.plan_joints(q, goal)
        was_held = self.held()
        if lift:
            self.move(run, lift)
        self.move(run, path)
        if was_held and not self.held():
            raise SkillError('dropped', 'the cube was lost during the move')

    def do_set_gripper(self, run, req):
        v = req.value
        if not (math.isfinite(v) and 0.0 <= v <= 0.09):
            raise SkillError('aborted', f'opening {v} is outside 0..0.09 m')
        if v < self.width() - 0.001:
            if not (self.held() and v < self.width()):
                self.holding = False
                self.close_hand(run, v)
            return 'something cube-sized is held' if self.holding else 'closed, nothing held'
        self.open_hand(run, v)


class _Planning:
    """Counts planning in wall time and takes it out of the motion time."""

    def __init__(self, server, run):
        self.s, self.run = server, run

    def __enter__(self):
        self.s.check_cancel(self.run)
        self.wall, self.sim = time.monotonic(), self.s.sim_now

    def __exit__(self, *_):
        self.run.plan_wall += time.monotonic() - self.wall
        self.run.planning_sim += self.s.sim_now - self.sim


def seconds(point):
    return point.time_from_start.sec + point.time_from_start.nanosec * 1e-9


def rest_of(traj, ran):
    """What is left of an arm trajectory stopped after `ran` seconds. The arm stands near the point at `ran`; it gets
    RESUME_S to reach the speed of the point half that time further on, which is what constant acceleration needs."""
    pts = traj.points
    i = next((k for k, p in enumerate(pts) if seconds(p) >= ran + RESUME_S / 2), len(pts) - 1)
    out, t_i = JointTrajectory(joint_names=traj.joint_names), seconds(pts[i])
    for p in pts[i:]:
        out.points.append(JointTrajectoryPoint(positions=p.positions, velocities=p.velocities,
                                               time_from_start=Duration(seconds=seconds(p) - t_i + RESUME_S).to_msg()))
    return out


def shifted(traj, by):
    """The same trajectory, starting `by` seconds later in it. Points already passed are dropped."""
    out = JointTrajectory(joint_names=traj.joint_names)
    for p in traj.points:
        if seconds(p) - by > 0.02:
            out.points.append(JointTrajectoryPoint(positions=p.positions, time_from_start=Duration(seconds=seconds(p) - by).to_msg()))
    return out


def finger_trajectory(openings, times):
    t = JointTrajectory(joint_names=FINGERS)
    for o, s in zip(openings, times):
        t.points.append(JointTrajectoryPoint(positions=[o / 2, o / 2], time_from_start=Duration(seconds=s).to_msg()))
    return t


def main():
    rclpy.init()
    node, ex = SkillServer(), MultiThreadedExecutor(8)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
