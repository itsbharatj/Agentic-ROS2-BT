"""LIBERO as its own process (Python 3.10, robosuite 1.4), served on a Unix socket. No ROS in here.

It is a thin wrapper: it applies LIBERO's own 7-number OSC_POSE actions, renders cameras and reports what the robot itself
can measure. Object poses and LIBERO's success flag leave this process only through `truth`, which the bridge
offers on /sim/ground_truth and nowhere else.

The environment class, task file, asset folder and initial states can be replaced (command line, or per reset in the scene), for
variants of LIBERO. Every action is one env.step at LIBERO's own 20 Hz, idle ones too, and nothing about objects is cached here.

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
    with open(os.path.join(root, 'libero/libero/benchmark/libero_suite_task_map.py')) as f:
        exec(f.read(), ns)
    return ns['libero_task_map'][suite]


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

    def load(self, task, init, bddl=None, init_file=None, env_class=None):
        """task and init are numbers in the suite; bddl, init_file and env_class ("module:Class") replace the task's own."""
        name = self.names[task]
        bddl = bddl or os.path.join(self.base, 'bddl_files', self.suite, name + '.bddl')
        env_class = env_class or self.env_class
        if self.loaded != (bddl, env_class):
            module, cls = env_class.split(':')
            cls = getattr(importlib.import_module(module), cls)
            if self.assets:
                use_assets(self.assets)
            if self.env:
                self.env.close()
            self.env = cls(bddl_file_name=bddl, use_camera_obs=False, ignore_done=True, camera_heights=128, camera_widths=128)
            self.env.seed(0)
            self.loaded = (bddl, env_class)
        self.env.reset()
        self.env.set_init_state(load_init_states(init_file or self.init_file(name))[init])
        self.steps = 0
        for _ in range(SETTLE_STEPS):
            self.env.step([0.0] * 6 + [-1.0])
        return self.robot_state()

    # -- what the robot can know
    def robot_state(self):
        r, d = self.env.robots[0], self.env.sim.data
        c = r.controller
        q = [float(d.qpos[i]) for i in r._ref_joint_pos_indexes]
        f = [float(d.qpos[i]) for i in r._ref_gripper_joint_pos_indexes]
        return dict(tip=[float(v) for v in c.ee_pos], rot=[[float(v) for v in row] for row in c.ee_ori_mat], joints=q,
                    fingers=f, width=float(f[0] - f[1]), t=float(self.env.env.cur_time), steps=self.steps)

    def step(self, action):
        self.env.step(action)
        self.steps += 1
        self.env.robots[0].controller.update(force=True)
        return self.robot_state()

    def render(self, camera, width, height):
        """RGB image and the camera's calibration: intrinsics and pose. The wrist camera's pose is that of the hand."""
        sim = self.env.sim
        img = sim.render(camera_name=camera, width=width, height=height)[::-1]
        i = sim.model.camera_name2id(camera)
        f = height / 2 / np.tan(np.radians(float(sim.model.cam_fovy[i])) / 2)
        rot = np.array(sim.data.cam_xmat[i]).reshape(3, 3) @ np.diag([1, -1, -1])  # MuJoCo looks along -z; ROS optical +z
        info = dict(width=width, height=height, f=float(f), cx=width / 2, cy=height / 2,
                    pos=[float(v) for v in sim.data.cam_xpos[i]], rot=rot.tolist())
        return info, np.ascontiguousarray(img).tobytes()

    # -- referee only
    def truth(self):
        e = self.env.env
        objs = {}
        for n, b in e.obj_body_id.items():
            if n != 'floor':
                q = e.sim.data.body_xquat[b]
                objs[n[:-2] if n.endswith('_1') else n] = [float(v) for v in e.sim.data.body_xpos[b]] + [float(v) for v in q]
        extents = {n: [x['lo'], x['hi']] for n in objs for x in [self.extent(n)]}
        return dict(objects=objs, extents=extents, target=e.obj_of_interest[0][:-2], success=bool(self.env.check_success()),
                    steps=self.steps)

    def extent(self, obj):
        """World bounding box of an object's collision geoms. Part of the ground truth: scripted check and test oracle only."""
        m, d = self.env.sim.model, self.env.sim.data
        b = self.env.env.obj_body_id[obj + '_1']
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
        p = np.concatenate(pts)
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
                if op == 'render':
                    out, raw = sim.render(**q)
                elif op in ('list_tasks', 'load', 'step', 'robot_state', 'truth', 'extent'):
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
