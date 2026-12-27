"""Starts and talks to sim/libero_sim.py, which runs in LIBERO's own Python."""
import json
import os
import socket
import struct
import subprocess
import tempfile
import threading
import time


class SimError(RuntimeError):
    pass


class SimClient:
    def __init__(self, script, python, libero, extra=(), timeout=120.0):
        self.dir = tempfile.mkdtemp(prefix='libero_sim_')
        path = os.path.join(self.dir, 's')
        env = dict(os.environ, MUJOCO_GL=os.environ.get('MUJOCO_GL', 'glx'), LIBERO_ROOT=str(libero))
        for k in ('PYTHONPATH', 'PYTHONHOME', 'LD_LIBRARY_PATH'):  # nothing of the ROS environment may leak in
            env.pop(k, None)
        self.log = open(os.path.join(self.dir, 'log'), 'w')
        self.proc = subprocess.Popen([str(python), str(script), '--socket', path, *extra], env=env, stdout=self.log, stderr=self.log)
        self.lock, self.sock = threading.Lock(), socket.socket(socket.AF_UNIX)
        end = time.monotonic() + timeout
        while True:
            try:
                self.sock.connect(path)
                break
            except OSError:
                if self.proc.poll() is not None or time.monotonic() > end:
                    raise SimError(f'the simulator did not start, see {self.log.name}')
                time.sleep(0.05)
        self.sock.settimeout(timeout)

    def _take(self, n):
        buf = bytearray()
        while len(buf) < n:
            part = self.sock.recv(n - len(buf))
            if not part:
                raise SimError(f'the simulator went away, see {self.log.name}')
            buf += part
        return bytes(buf)

    def call(self, op, **kw):
        """-> (reply dict, raw bytes)"""
        q = json.dumps(dict(kw, op=op)).encode()
        with self.lock:
            try:
                self.sock.sendall(struct.pack('!I', len(q)) + q)
                d = json.loads(self._take(struct.unpack('!I', self._take(4))[0]))
                raw = self._take(d.pop('bytes', 0))
            except OSError as e:
                raise SimError(f'simulator connection: {e}, see {self.log.name}') from e
        if 'error' in d:
            raise SimError(d['error'])
        return d, raw

    def close(self):
        self.sock.close()
        try:
            self.proc.wait(10)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
        self.log.close()
