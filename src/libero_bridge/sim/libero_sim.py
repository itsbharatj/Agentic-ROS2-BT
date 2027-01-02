"""LIBERO as its own process (Python 3.10, robosuite 1.4), served on a Unix socket. No ROS in here.

It is a thin wrapper: it applies LIBERO's own 7-number OSC_POSE actions, renders cameras and reports what the robot itself
can measure. Object poses and LIBERO's success flag leave this process only through `truth`, which the bridge
offers on /sim/ground_truth and nowhere else.

The environment class, task file, asset folder and initial states can be replaced (command line, or per reset in the scene), for
variants of LIBERO. With LIBERO-Pro 2.0 (an environment that has begin_perturbation_rollout) images and robot state come from its
observations, i.e. through its observation filter, rendered at every step as there. Every action is one env.step at LIBERO's own 20 Hz, idle ones too, and nothing about objects is cached here.

Message: 4-byte length + JSON, then (if "bytes" is in the JSON) that many raw bytes. One reply per request.
"""
import argparse
import importlib
import io
import json
import os
import pickle
import socket
import struct
import sys
import zipfile

import numpy as np

SUITE = 'libero_object'
ENV_CLASS = 'libero.libero.envs:OffScreenRenderEnv'
VIEW = 720         # pixels, square, per policy camera
CAMERAS = ('agentview', 'robot0_eye_in_hand')
SETTLE_STEPS = 10  # LIBERO's evaluation also lets the objects settle first


# ---- LIBERO's fixed initial states, read without torch -------------------------------------------------------------
class _NumpyOnly(pickle.Unpickler):
    """The init files are torch.save archives that hold one numpy array. Refuse anything else."""
    OK = {('numpy.core.multiarray', '_reconstruct'), ('numpy', 'ndarray'), ('numpy', 'dtype'), ('_codecs', 'encode')}

    def find_class(self, module, name):
        if (module, name) not in self.OK:
            raise pickle.UnpicklingError(f'unexpected {module}.{name} in an init file')
        return super().find_class(module, name)


def load_init_states(path):
    with zipfile.ZipFile(path) as z:
        name, = [n for n in z.namelist() if n.endswith('data.pkl')]
        a = _NumpyOnly(io.BytesIO(z.read(name)), encoding='latin1').load()
    if not isinstance(a, np.ndarray) or a.ndim != 2:
        raise ValueError(f'{path}: not a table of states')
    return a


def tasks(root, suite=SUITE):
    """Task names in LIBERO's own order (task_order_index 0), without importing its torch-dependent benchmark module."""
    ns = {}
    paths = [os.path.join(root, 'libero/libero', p) for p in ('benchmark/libero_suite_task_map.py', 'libero_suite_task_map.py')]
    with open(next(p for p in paths if os.path.exists(p))) as f:
        exec(f.read(), ns)
    return ns['libero_task_map'][suite]


def _matrix(q):
    x, y, z, w = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def use_assets(folder):
    """LIBERO's object classes look for <absolute_path>/assets, a global of each module."""
    folder = os.path.abspath(folder)
    if os.path.basename(folder) != 'assets' or not os.path.isdir(folder):
        raise ValueError('the asset folder must exist and be named "assets"')
    for name, m in list(sys.modules.items()):
        if name.startswith('libero.libero.envs') and hasattr(m, 'absolute_path'):
            m.absolute_path = os.path.dirname(folder)


class Sim:
    def __init__(self, root, suite=SUITE, env_class=ENV_CLASS, assets=None):
        self.env, self.loaded, self.suite, self.env_class, self.assets = None, None, suite, env_class, assets
        self.base = os.path.join(root, 'libero/libero')
        self.names = tasks(root, suite)

    # -- set-up
    def list_tasks(self):
        out = []
        for i, n in enumerate(self.names):
            out.append(dict(index=i, name=n, instruction=n.replace('_', ' '), init_states=len(load_init_states(self.init_file(n)))))
        return dict(tasks=out)

    def init_file(self, name):
        return os.path.join(self.base, 'init_files', self.suite, name + '.pruned_init')

    def load(self, task, init, bddl=None, init_file=None, env_class=None, seed=0):
        """task and init are numbers in the suite; bddl, init_file and env_class ("module:Class") replace the task's own."""
        name = self.names[task]
        self.wording = name.replace('_', ' ')
        bddl = bddl or os.path.join(self.base, 'bddl_files', self.suite, name + '.bddl')
        env_class = env_class or self.env_class
        if self.loaded != (bddl, env_class):
            module, cls = env_class.split(':')
            cls = getattr(importlib.import_module(module), cls)
            if self.assets:
                use_assets(self.assets)
            if self.env:
                self.env.close()
            self.filtered = hasattr(cls, 'begin_perturbation_rollout')
            self.env = cls(bddl_file_name=bddl, use_camera_obs=self.filtered, ignore_done=True, camera_names=list(CAMERAS),
                           camera_heights=VIEW, camera_widths=VIEW)
            self.env.seed(0)
            self.loaded = (bddl, env_class)
        if self.filtered:
            self.env.set_perturbation_seed(seed)
        self.env.reset()
        self.obs = self.env.set_init_state(load_init_states(init_file or self.init_file(name))[init])
        self.steps, self.first_success, self.fault = 0, None, ''
        for _ in range(SETTLE_STEPS):
            self.obs = self.env.step([0.0] * 6 + [-1.0])[0]
        self.calibrate()
        return self.robot_state()

    def calibrate(self):
        """The calibration the policies work with: camera poses before anything is disturbed. The hand camera's is relative to the hand.
        If a disturbance moves a camera later, nobody is told, as on a real robot."""
        d, r = self.env.sim.data, self.env.robots[0]
        pos, rot = np.array(r.controller.ee_pos), np.array(r.controller.ee_ori_mat)
        self.tool = _matrix(self.obs['robot0_eef_quat']).T @ rot  # LIBERO reports the hand's orientation, the skills use the tool's
        self.nominal = {}
        for c in CAMERAS:
            i = self.env.sim.model.camera_name2id(c)
            p, m = np.array(d.cam_xpos[i]), np.array(d.cam_xmat[i]).reshape(3, 3) @ np.diag([1, -1, -1])
            self.nominal[c] = (p, m) if c == 'agentview' else (rot.T @ (p - pos), rot.T @ m)

    def begin(self, seed=0):
        """The policy's run starts now: counts from here, and LIBERO-Pro arms its disturbance."""
        if self.filtered:
            self.env.set_perturbation_seed(seed)
            self.obs = self.env.begin_perturbation_rollout()
        self.steps, self.first_success = 0, None
        return self.robot_state()

    # -- what the robot can know
    def robot_state(self):
        r, d = self.env.robots[0], self.env.sim.data
        c = r.controller
        if self.filtered:
            o = self.obs
            f = [float(v) for v in o['robot0_gripper_qpos']]
            return dict(tip=[float(v) for v in o['robot0_eef_pos']], rot=(_matrix(o['robot0_eef_quat']) @ self.tool).tolist(),
                        joints=[float(v) for v in np.arctan2(o['robot0_joint_pos_sin'], o['robot0_joint_pos_cos'])], fingers=f,
                        width=f[0] - f[1], t=float(self.env.env.cur_time), steps=self.steps)
        q = [float(d.qpos[i]) for i in r._ref_joint_pos_indexes]
        f = [float(d.qpos[i]) for i in r._ref_gripper_joint_pos_indexes]
        return dict(tip=[float(v) for v in c.ee_pos], rot=[[float(v) for v in row] for row in c.ee_ori_mat], joints=q,
                    fingers=f, width=float(f[0] - f[1]), t=float(self.env.env.cur_time), steps=self.steps)

    def step(self, action):
        try:
            self.obs = self.env.step(action)[0]
        except Exception as e:
            self.fault = repr(e)  # kept for the referee: the run is not a result
            raise
        self.steps += 1
        if self.first_success is None and self.env.check_success():
            self.first_success = self.steps
        self.env.robots[0].controller.update(force=True)
        return self.robot_state()

    def view(self, camera):
        """What a policy camera shows, with its nominal calibration."""
        f = VIEW / 2 / np.tan(np.radians(float(self.env.sim.model.cam_fovy[self.env.sim.model.camera_name2id(camera)])) / 2)
        img = self.obs[camera + '_image'][::-1] if self.filtered else None
        if img is None:
            img = self.env.sim.render(camera_name=camera, width=VIEW, height=VIEW)[::-1]
        pos, rot = self.nominal[camera]
        if camera != 'agentview':
            s = self.robot_state()
            hand = np.array(s['rot'])
            pos, rot = np.array(s['tip']) + hand @ pos, hand @ rot
        info = dict(width=VIEW, height=VIEW, f=float(f), cx=VIEW / 2, cy=VIEW / 2, pos=[float(v) for v in pos], rot=np.asarray(rot).tolist(),
                    instruction=self.instruction())
        return info, np.ascontiguousarray(img).tobytes()

    def render(self, camera, width, height):
        """RGB image of any camera as it is, for videos. Not for policies."""
        sim = self.env.sim
        img = sim.render(camera_name=camera, width=width, height=height)[::-1]
        return dict(width=width, height=height), np.ascontiguousarray(img).tobytes()

    # -- referee only
    def truth(self):
        e = self.env.env
        objs = {}
        for n, b in e.obj_body_id.items():
            if n != 'floor':
                q = e.sim.data.body_xquat[b]
                objs[n[:-2] if n.endswith('_1') else n] = [float(v) for v in e.sim.data.body_xpos[b]] + [float(v) for v in q]
        extents = {n: [x['lo'], x['hi']] for n in objs for x in [self.extent(n)]}
        out = dict(objects=objs, extents=extents, target=e.obj_of_interest[0][:-2], success=bool(self.env.check_success()),
                   steps=self.steps, first_success=self.first_success, fault=self.fault)
        if self.filtered:
            out['disturbance'] = json.loads(json.dumps(e.perturbation_runtime.diagnostics(), default=str))
        return out

    def instruction(self):
        """As the cell words it now. LIBERO-Pro may word it differently during a run."""
        if not self.filtered:
            return ''
        now, base = str(self.env.language_instruction), str(self.env._base_language_instruction)
        return now.replace(base, self.wording) if base in now else now

    def extent(self, obj):
        """World bounding box of an object's collision geoms. Part of the ground truth: scripted check and test oracle only."""
        m, d = self.env.sim.model, self.env.sim.data
        ids = self.env.env.obj_body_id
        b = ids[obj + '_1' if obj + '_1' in ids else obj]
        pts = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            s, t = np.array(m.geom_size[g]), m.geom_type[g]
            if t == 2:
                s = np.repeat(s[0], 3)
            elif t in (3, 5):
                s = np.array([s[0], s[0], s[1] + (s[0] if t == 3 else 0)])
            elif t != 6:
                continue
            c = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * s
            pts.append(c @ np.array(d.geom_xmat[g]).reshape(3, 3).T + d.geom_xpos[g])
        p = np.concatenate(pts) if pts else np.array([d.body_xpos[b]])  # added items may be meshes only
        return dict(lo=p.min(0).tolist(), hi=p.max(0).tolist())


def recv(c):
    def take(n):
        buf = b''
        while len(buf) < n:
            part = c.recv(n - len(buf))
            if not part:
                raise EOFError
            buf += part
        return buf
    return json.loads(take(struct.unpack('!I', take(4))[0]))


def send(c, d, raw=b''):
    d = json.dumps(dict(d, bytes=len(raw))).encode()
    c.sendall(struct.pack('!I', len(d)) + d + raw)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--socket', required=True)
    ap.add_argument('--libero', default=os.environ.get('LIBERO_ROOT'), help='LIBERO checkout')
    ap.add_argument('--suite', default=SUITE)
    ap.add_argument('--env-class', default=ENV_CLASS, help='module:Class with the interface of OffScreenRenderEnv')
    ap.add_argument('--assets', help='asset folder to use instead of the one in the checkout')
    a = ap.parse_args()
    sys.path.insert(0, a.libero)
    sim = Sim(a.libero, a.suite, a.env_class, a.assets)
    if os.path.exists(a.socket):
        os.unlink(a.socket)
    s = socket.socket(socket.AF_UNIX)
    s.bind(a.socket)
    s.listen(1)
    print('libero_sim ready', flush=True)
    c, _ = s.accept()  # one client; the process ends with it
    try:
        while True:
            q = recv(c)
            op = q.pop('op')
            raw = b''
            try:
                if op in ('render', 'view'):
                    out, raw = getattr(sim, op)(**q)
                elif op in ('list_tasks', 'load', 'begin', 'step', 'robot_state', 'truth', 'extent'):
                    out = getattr(sim, op)(**q)
                else:
                    raise ValueError(f'unknown op {op}')
            except Exception as e:  # report it, do not die
                import traceback
                traceback.print_exc()
                out, raw = dict(error=repr(e)), b''
            send(c, out, raw)
    except EOFError:
        pass
    finally:
        s.close()
        os.unlink(a.socket)


if __name__ == '__main__':
    main()
