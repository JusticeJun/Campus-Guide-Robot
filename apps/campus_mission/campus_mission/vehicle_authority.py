"""Yield preparation authority when FCU state changes outside our commands."""
from contextlib import contextmanager
import threading
import time


OVERRIDE = '차량 상태가 외부에서 변경되어 웹 준비를 중단했습니다.'


def rover_mode(mode):
    """MAVROS may publish a numeric mode before identifying the ArduRover.

    These are the ArduRover entries in MAVROS uas_stringify.cpp, not PX4 or
    Copter mode numbers. Unknown modes remain distinct (never ignored).
    """
    modes = {0: 'MANUAL', 1: 'ACRO', 3: 'STEERING', 4: 'HOLD', 5: 'LOITER',
             6: 'FOLLOW', 7: 'SIMPLE', 10: 'AUTO', 11: 'RTL', 12: 'SMART_RTL',
             15: 'GUIDED', 16: 'INITIALISING'}
    return {f'CMODE({number})': name for number, name in modes.items()}.get(mode, mode)


class VehicleAuthority:
    def __init__(self):
        self.lock = threading.RLock()
        self.revision = 0
        self.previous = None
        self.expected = {}
        self.reconnect_deadline = 0.0
        self.reconnecting = False
        self.last_change = None

    def revoke(self, reason, before, after):
        self.revision += 1
        self.last_change = {'revision': self.revision, 'reason': reason,
                            'before': before, 'after': after, 'time': time.time()}
        self.expected.clear()

    def expect_reconnect(self, revision):
        with self.lock:
            self.check(revision)
            self.reconnect_deadline = time.monotonic() + 240
            self.reconnecting = False

    def observe(self, state):
        with self.lock:
            if not state.get('connected'):
                if time.monotonic() < self.reconnect_deadline:
                    # Keep the last armed/mode values so manual changes during
                    # our service restart are still detected on reconnect.
                    self.reconnecting = True
                    return
                # A reconnect must not revive an outstanding preparation.
                if self.previous is not None:
                    self.revoke('disconnected', self.previous, None)
                self.previous = None
                self.expected.clear()
                return
            current = {key: state[key] for key in ('armed', 'mode')}
            current['mode'] = rover_mode(current['mode'])
            if self.previous is not None:
                for key, value in current.items():
                    if value != self.previous[key]:
                        if key in self.expected and value == self.expected[key]:
                            del self.expected[key]
                        else:
                            self.revoke(key, self.previous, current)
            self.previous = current
            if self.reconnecting:
                self.reconnect_deadline = 0.0
                self.reconnecting = False

    def check(self, revision):
        with self.lock:
            if revision != self.revision:
                raise RuntimeError(OVERRIDE)

    @contextmanager
    def expect(self, revision, **changes):
        with self.lock:
            self.check(revision)
            self.expected.update({key: rover_mode(value) if key == 'mode' else value
                                  for key, value in changes.items()})
        try:
            yield
        finally:
            with self.lock:
                for key in changes:
                    self.expected.pop(key, None)
