"""Record /scene_cam/image to mp4 with the current step overlaid. Playback is sim time (10 frames per simulated second)."""
import argparse
import json
import subprocess
import threading
import time
from pathlib import Path

import cv2
from sensor_msgs.msg import Image
from std_msgs.msg import String

FPS = 10


def overlay(frame, title, text, sim_t):
    h, w = frame.shape[:2]
    out = frame.copy()
    out[h - 44:] = (out[h - 44:] * 0.35).astype(out.dtype)
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(out, f'{title}   t={sim_t:.1f} s', (8, h - 26), font, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
    text = text.encode('ascii', 'replace').decode()
    cv2.putText(out, text if len(text) < 84 else text[:81] + '...', (8, h - 9), font, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    return out


class Writer:
    """H.264 through ffmpeg."""

    def __init__(self, path, w, h, fps=FPS):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.p = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', str(fps),
             '-i', '-', '-vcodec', 'libx264', '-preset', 'veryfast', '-crf', '24', '-pix_fmt', 'yuv420p', str(path)],
            stdin=subprocess.PIPE)

    def write(self, frame):
        self.p.stdin.write(frame.tobytes())

    def close(self):
        self.p.stdin.close()
        if self.p.wait(timeout=60):
            raise RuntimeError('ffmpeg failed to write the video')


class Recorder:
    """Attach to a spinning node; also shows the running tree node from /bt/events."""

    def __init__(self, node, path, title):
        self.path, self.title, self.writer, self.t0, self.frames, self.text = path, title, None, None, 0, ''
        self.wall0 = None
        self.lock, self.open = threading.Lock(), True
        self.node = node
        self.subs = [node.create_subscription(Image, '/scene_cam/image', self.on_image, 10),
                     node.create_subscription(String, '/agent/status', self.on_status, 10),
                     node.create_subscription(String, '/bt/events', self.on_event, 100)]

    def on_status(self, m):
        self.text = m.data

    def on_event(self, m):
        e = json.loads(m.data)
        if e.get('to') == 'RUNNING' and e.get('node') in ('Home', 'Approach', 'Grasp', 'Carry', 'PlaceAt', 'ReplaySegment'):
            self.text = {'PlaceAt': 'PlaceAt (planned)', 'ReplaySegment': 'ReplaySegment (recording)'}.get(e['node'], e['node'])

    def on_image(self, m):
        from .ros_io import to_bgr
        with self.lock:
            if not self.open:
                return
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if self.writer is None:
                self.writer, self.t0, self.wall0 = Writer(self.path, m.width, m.height), t, time.time()
            self.writer.write(overlay(to_bgr(m), self.title, self.text, t - self.t0))
            self.frames += 1

    def info(self):
        """Position in the file = (sim time - video_first_frame_sim_t), as long as no frame was lost."""
        return dict(video_first_frame_sim_t=self.t0, video_first_frame_wall=self.wall0, video_frames=self.frames, video_fps=FPS)

    def close(self):
        for s in self.subs:
            self.node.destroy_subscription(s)
        with self.lock:
            self.open = False
            if self.writer:
                self.writer.close()
        return self.frames


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out')
    ap.add_argument('--title', default='')
    ap.add_argument('--seconds', type=float, default=0, help='wall seconds; 0 = until Ctrl-C')
    a = ap.parse_args()
    from rclpy.node import Node
    from .ros_io import Ros
    with Ros(Node, node_name='video_recorder') as node:
        rec, end = Recorder(node, a.out, a.title), time.monotonic() + a.seconds
        try:
            while not a.seconds or time.monotonic() < end:
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        print(f'{rec.close()} frames -> {a.out}')


if __name__ == '__main__':
    main()
