"""Live state: the running episode from the files, plus /bt/events, /agent/status and the cameras if ROS is there.

Without ROS (not installed, or nothing publishing) everything else keeps working and `state()` says why the live part is empty.
Only subscribes; never publishes, calls or commands anything.
"""
import json
import threading
import time
from collections import deque

from . import timeline
from .store import clean

CAMERAS = {'overhead': '/overhead/image', 'scene': '/scene_cam/image'}
IDLE_S = 15  # stop receiving images when nobody has asked for this long
KEEP = 20000


class Live:
    def __init__(self, use_ros=True):
        self.lock = threading.Lock()
        self.events, self.count = deque(maxlen=KEEP), 0
        self.status, self.status_t, self.images, self.subs, self.asked = '', None, {}, {}, {}
        self.node, self.reason = None, 'ROS is switched off (--no-ros)'
        if use_ros:
            try:
                self._start()
            except Exception as e:  # no rclpy, no RMW, bad environment: the console still works on files
                self.reason = f'ROS is not available: {type(e).__name__}: {e}'

    def _start(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile
        from std_msgs.msg import String
        try:
            from rclpy.signals import SignalHandlerOptions
        except ImportError:
            from rclpy.executors import SignalHandlerOptions
        self.context = rclpy.Context()
        rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('agentic_web', context=self.context)
        self.node.create_subscription(String, '/bt/events', self._on_event, QoSProfile(depth=1000))
        self.node.create_subscription(String, '/agent/status', self._on_status, 10)
        self.node.create_timer(1.0, self._cameras)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.reason = ''

    def _spin(self):
        try:
            self.executor.spin()
        except Exception as e:
            self.node, self.reason = None, f'ROS stopped: {type(e).__name__}: {e}'

    def close(self):
        if self.node:
            self.executor.shutdown()
            self.thread.join(timeout=3)
            self.node.destroy_node()
            self.context.try_shutdown()
            self.node = None

    # -- callbacks (one executor thread)
    def _on_event(self, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        if isinstance(e, dict):
            with self.lock:
                self.count += 1
                self.events.append(dict(clean(e), n=self.count, received=time.time()))

    def _on_status(self, m):
        self.status, self.status_t = m.data, time.time()

    def _cameras(self):
        """Subscribe only while someone is looking: images cost CPU on a small machine."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        for name, topic in CAMERAS.items():
            wanted = time.time() - self.asked.get(name, 0) < IDLE_S
            if wanted and name not in self.subs:
                self.subs[name] = self.node.create_subscription(
                    Image, topic, lambda m, n=name: self.images.__setitem__(n, (m, time.time())), qos_profile_sensor_data)
            elif not wanted and name in self.subs:
                self.node.destroy_subscription(self.subs.pop(name))
                self.images.pop(name, None)

    # -- read side
    def why(self, camera):
        if camera not in CAMERAS:
            return f"no camera {camera!r}; use {' or '.join(CAMERAS)}"
        return self.reason or f'no image received on {CAMERAS[camera]} yet'

    def frame(self, camera):
        """Latest image as JPEG, or None."""
        if camera not in CAMERAS or not self.node:
            return None
        self.asked[camera] = time.time()
        got = self.images.get(camera)
        if not got or time.time() - got[1] > 10:
            return None
        import cv2
        import numpy as np
        m = got[0]
        if m.encoding not in ('rgb8', 'bgr8') or len(m.data) < m.height * m.step:
            return None
        a = np.frombuffer(bytes(m.data), np.uint8)[:m.height * m.step].reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        ok, buf = cv2.imencode('.jpg', a if m.encoding == 'bgr8' else a[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 75])
        return buf.tobytes() if ok else None

    def tree_events(self, run, ep):
        """Events of the tree run in progress, for the running vlm_bt episode only."""
        current, since = run.marker()
        if current != ep or (run.path / 'episodes' / f'{ep}.json').exists():
            return None
        with self.lock:
            ev = [e for e in self.events if e['received'] >= since]
        return [{k: v for k, v in e.items() if k not in ('n', 'received')} for e in ev]

    def state(self, store, after=0):
        now, running = time.time(), []
        for r in store.runs():
            ep = r.marker()[0]
            if ep and ep in r.stems() and (s := r.summary(ep))['status'] == 'in_progress':
                stem, calls = timeline.episode_calls(r, ep)
                last = timeline.call_view(r, stem, calls[-1], attempt=ep) if calls else None
                running.append(dict(summary=s, last_call=last, progress={k: r.overview()[k] for k in ('planned', 'finished')}))
        with self.lock:
            ev = [e for e in self.events if e['n'] > after][-200:]
            last_t = self.events[-1]['received'] if self.events else None
        age = lambda t: None if t is None else round(now - t, 1)  # noqa: E731
        return dict(now=now, running=running,
                    ros=dict(available=self.node is not None, reason=self.reason, agent_status=self.status,
                             agent_status_age_s=age(self.status_t), last_event_age_s=age(last_t), events_received=self.count,
                             cameras={n: bool(self.images.get(n)) for n in CAMERAS}), events=ev, last_event=self.count)
