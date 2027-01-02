"""What the policies may touch in the LIBERO cell, and the referee for the experiment runner."""
import json
import time
from types import SimpleNamespace

import numpy as np
from agentic_policy.basket import TwoViews
from agentic_policy.geometry import Camera
from agentic_policy.ros_io import InfraError, Referee, RosIO, to_bgr
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from .summary import wrong_in_basket


class LiberoIO(RosIO):
    """RosIO with two cameras in one image, and simulated time that only advances on request."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self._views, self._last = {}, None
        for n in ('overhead', 'front'):
            self.create_subscription(Image, f'/{n}/image', lambda m, n=n: self._views.__setitem__(n, m), 2, callback_group=self.group)
        self._sim = {n: self.create_client(Trigger, f'/sim/{n}', callback_group=self.group) for n in ('look', 'robot', 'settle', 'finished')}

    def _ask(self, name):
        r = self.call(self._sim[name], Trigger.Request(), 60.0)
        if not r.success:
            raise InfraError(f'/sim/{name}: {r.message}')
        return json.loads(r.message)

    def _result(self, handle, future, name, timeout):
        """Seen once in about 60 calls: the bridge finished a skill, but its result never arrived here. So if one is overdue, ask the
        bridge whether exactly this goal has ended, and take its result from there."""
        end = time.monotonic() + timeout
        while True:
            try:
                self.wait(future.done, 10.0, f'{name} to finish')
                return future.result().result
            except InfraError:
                r = self._ask('finished').get(bytes(handle.goal_id.uuid).hex())
                if r and not future.done():
                    self.get_logger().warning(f'{name}: result message lost, taken from the bridge')
                    return SimpleNamespace(**r)
                if time.monotonic() > end:
                    raise

    def image(self, timeout=30.0):
        for tries_left in (2, 1, 0):
            d = self._ask('look')
            want = d['stamp']
            try:
                self.wait(lambda: len(self._views) == 2 and all([m.header.stamp.sec, m.header.stamp.nanosec] == want
                                                                for m in self._views.values()), timeout / 3, 'both camera images')
                break
            except InfraError:
                if not tries_left:
                    raise
        self._last = d
        both = np.hstack([to_bgr(self._views['overhead']), to_bgr(self._views['front'])])
        w = d['cameras']['overhead']['width']
        both[:, w - 1:w + 1] = (0, 255, 255)
        return both

    def camera(self):
        """Calibration of the last image."""
        if self._last is None:
            self.image()
        cams = [Camera(c['f'], c['f'], c['cx'], c['cy'], c['width'], c['height'], tuple(c['pos']), np.array(c['rot']))
                for c in (self._last['cameras'][n] for n in ('overhead', 'front'))]
        return TwoViews(*cams, instruction=self._last['instruction'])

    def tip_pose(self):
        return tuple(self._ask('robot')['tip'])

    def gripper_width(self):
        return self._ask('robot')['width']

    def sleep_sim(self, s, timeout=60.0):
        t0 = self._ask('robot')['t']
        while self._ask('settle')['t'] < t0 + s - 1e-6:
            pass


class LiberoReferee(Referee):
    def reset(self, scene):
        from agentic_bt_interfaces.srv import ResetScene
        r = self.io.call(self._reset, ResetScene.Request(scene_json=json.dumps(
            {k: scene[k] for k in ('task', 'init', 'bddl', 'init_file', 'env_class') if k in scene})), 120.0)
        if not r.success:
            raise InfraError(f'reset failed: {r.message}')

    def truth(self):
        """LIBERO's success flag looks only at the target. Also note wrong items that ended up in the basket."""
        d = super().truth()
        d['wrong_in_basket'] = wrong_in_basket(d)
        if d.get('fault'):  # the simulator itself broke, for example a disturbance that found no valid place
            raise InfraError(f"simulator: {d['fault']}")
        return d


__all__ = ['LiberoIO', 'LiberoReferee']
