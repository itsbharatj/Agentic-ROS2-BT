"""Identity and wall times of one try at an episode, and a crash-proof copy of its /bt/events."""
import threading
import time
from datetime import datetime, timezone


def new_attempt_id(stem):
    """Unique within a run and sortable; also a safe file name."""
    now = datetime.now(timezone.utc)
    return f"{stem}-{now:%Y%m%dT%H%M%S}.{now.microsecond:06d}Z"


class Attempt:
    def __init__(self, stem, run_dir, attempt_id=None):
        self.id = attempt_id or new_attempt_id(stem)
        self.run_dir, self.path = run_dir, run_dir / 'events' / f'{self.id}.jsonl'
        self.wall_start = self.wall_end = None  # the same span as episode_wall_s
        self.lock, self.file, self.closed = threading.Lock(), None, False

    def start(self):
        self.wall_start = time.time()

    def end(self):
        self.wall_end = time.time()

    def on_event(self, msg):
        """Subscriber to /bt/events: one line per message, as received, on disk at once."""
        with self.lock:
            if self.closed:
                return
            if self.file is None:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                self.file = open(self.path, 'a')
            self.file.write(msg.data.replace('\n', ' ') + '\n')
            self.file.flush()

    def close(self):
        with self.lock:
            self.closed = True
            if self.file:
                self.file.close()

    def fields(self):
        """For the episode JSON and the .infraN file."""
        return dict(attempt_id=self.id, episode_wall_start=self.wall_start, episode_wall_end=self.wall_end,
                    bt_events_file=str(self.path.relative_to(self.run_dir)) if self.path.exists() else None)
