"""Map-specific initial guess; never substitutes for native registration evidence."""

import fcntl
import hashlib
import json
import math
import os
import tempfile
import threading
import time
from pathlib import Path

import yaml


LAST_LOCALIZATION_EVIDENCE = 'rtabmap_accepted_localization_pose'


def _valid_pose(pose):
    return isinstance(pose, list) and len(pose) == 6 and all(
        not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)
        for v in pose)


def map_identity(database, occupancy):
    """Cheap source identity: never hash or open the multi-GB live database."""
    database = Path(database).resolve()
    stat = database.stat()
    return {
        'database': str(database),
        'size': stat.st_size,
        'mtime_ns': stat.st_mtime_ns,
        'occupancy_sha256': hashlib.sha256(Path(occupancy).read_bytes()).hexdigest(),
    }


def load_startup_pose(filename, database, occupancy):
    """Return an RTAB initial_pose string and diagnostic; ignore invalid old hints."""
    filename = Path(filename)
    if not filename.is_file():
        return '', ''
    try:
        data = yaml.safe_load(filename.read_text())
        if not isinstance(data, dict):
            raise ValueError('expected a YAML mapping')
        if data.get('enabled') is False:
            return '', 'Startup pose disabled in ' + str(filename)
        if 'expires_at' in data and float(data['expires_at']) < time.time():
            return '', 'Startup pose hint expired: ' + str(filename)
        if data.get('enabled') is not True:
            raise ValueError('enabled must be a boolean')
        if data.get('frame_id') != 'map' or data.get('base_frame_id') != 'base_link':
            raise ValueError('expected map -> base_link')
        if data.get('source') != map_identity(database, occupancy):
            raise ValueError('source map changed; capture a new startup pose')
        pose = data.get('pose')
        if not isinstance(pose, list) or len(pose) != 6 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in pose
        ):
            raise ValueError('pose must contain finite x y z roll pitch yaw')
        return ' '.join(format(v, '.12g') for v in pose), 'Startup pose hint: ' + str(filename)
    except (OSError, ValueError, TypeError, yaml.YAMLError) as error:
        return '', f'Ignoring startup pose {filename}: {error}'


def load_last_localization(filename, database, occupancy):
    """
    Load a map-bound SEARCH HINT, never a ready verdict or current pose.

    The robot may have moved after the accepted observation, including by hand.
    Search must retain its origin/global alternatives and require a new match.
    """
    path = Path(filename).expanduser()
    if not path.is_file():
        return '', ''
    try:
        if path.stat().st_size > 16384:
            raise ValueError('hint exceeds size limit')
        data = json.loads(path.read_text())
        if (not isinstance(data, dict) or type(data.get('hint_version')) is not int
                or data['hint_version'] != 1
                or data.get('evidence') != LAST_LOCALIZATION_EVIDENCE
                or data.get('enabled') is not True
                or data.get('frame_id') != 'map' or data.get('base_frame_id') != 'base_link'):
            raise ValueError('expected an accepted map -> base_link observation')
        if data.get('source') != map_identity(database, occupancy):
            raise ValueError('source map changed')
        if not _valid_pose(data.get('pose')):
            raise ValueError('pose must contain finite x y z roll pitch yaw')
        for key in ('captured_stamp_ns', 'received_at_ns'):
            if type(data.get(key)) is not int or data[key] <= 0:
                raise ValueError('missing observation timestamp')
        if (data['captured_stamp_ns'] > data['received_at_ns']+200_000_000
                or data['received_at_ns'] > time.time_ns()+1_000_000_000):
            raise ValueError('observation timestamp is in the future')
        return (' '.join(format(v, '.12g') for v in data['pose']),
                f'Last accepted localization search hint: {path}')
    except (OSError, ValueError, TypeError, json.JSONDecodeError) as error:
        return '', f'Ignoring last localization hint {path}: {error}'


def save_last_localization(filename, source, pose, captured_stamp_ns, received_at_ns,
                           odometry=None):
    """
    Persist the accepted capture pose; never project drifting odometry to map.

    Called only by the background writer, not a ROS control callback. Source
    identity is supplied from the startup cache, so this never opens the map DB.
    """
    if (not _valid_pose(pose) or type(captured_stamp_ns) is not int or captured_stamp_ns <= 0
            or type(received_at_ns) is not int or received_at_ns <= 0
            or captured_stamp_ns > received_at_ns+200_000_000):
        raise ValueError('invalid accepted localization observation')
    data = {
        'hint_version': 1, 'evidence': LAST_LOCALIZATION_EVIDENCE, 'enabled': True,
        'frame_id': 'map', 'base_frame_id': 'base_link', 'source': source,
        'pose': list(pose), 'captured_stamp_ns': captured_stamp_ns,
        'received_at_ns': received_at_ns, 'odometry_evidence': odometry,
    }
    payload = json.dumps(data, allow_nan=False, separators=(',', ':'))+'\n'
    if len(payload.encode()) > 16384:
        raise ValueError('hint exceeds size limit')
    path = Path(filename).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    # A delayed old process/replay cannot replace a newer accepted observation.
    # Only this worker may wait for the tiny state-file lease.
    with path.with_suffix(path.suffix+'.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX)
        try:
            if path.is_file() and path.stat().st_size <= 16384:
                previous = json.loads(path.read_text())
                if (
                    isinstance(previous, dict)
                    and previous.get('source') == source
                    and previous.get('evidence') == LAST_LOCALIZATION_EVIDENCE
                    and type(previous.get('captured_stamp_ns')) is int
                    and previous['captured_stamp_ns'] >= captured_stamp_ns
                    and type(previous.get('received_at_ns')) is int
                    and previous['received_at_ns'] <= time.time_ns() + 1_000_000_000
                    and previous['captured_stamp_ns']
                    <= previous['received_at_ns'] + 200_000_000
                ):
                    return False
        except (OSError, ValueError, TypeError):
            pass  # A malformed old hint must not prevent a new accepted one.
        _write_atomic_hint(path, payload)
    return True


def _write_atomic_hint(path, payload):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, prefix=path.name+'.',
                                         suffix='.tmp', delete=False) as stream:
            temporary = stream.name
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        temporary = None
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        if temporary is not None:
            Path(temporary).unlink(missing_ok=True)


class LastLocalizationWriter:
    """A bounded latest-only queue keeps flash I/O off the driving executor."""

    def __init__(self, filename, source):
        self.filename, self.source = filename, dict(source)
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        self._last_stamp_ns = 0
        self.last_saved_stamp_ns = 0
        self.last_error = ''
        self._thread = threading.Thread(
            target=self._run, name='last-localization-writer', daemon=True
        )
        self._thread.start()

    def submit(self, pose, captured_stamp_ns, received_at_ns, odometry=None):
        if (not _valid_pose(pose) or type(captured_stamp_ns) is not int or captured_stamp_ns <= 0
                or type(received_at_ns) is not int or received_at_ns <= 0
                or captured_stamp_ns > received_at_ns+200_000_000):
            return False
        with self._condition:
            if self._closed or captured_stamp_ns <= self._last_stamp_ns:
                return False
            self._last_stamp_ns = captured_stamp_ns
            self._pending = (list(pose), captured_stamp_ns, received_at_ns, odometry)
            self._condition.notify()
        return True

    def _run(self):
        while True:
            with self._condition:
                while self._pending is None and not self._closed:
                    self._condition.wait()
                if self._pending is None:
                    return
                observation, self._pending = self._pending, None
            try:
                if save_last_localization(self.filename, self.source, *observation):
                    self.last_saved_stamp_ns = observation[1]
                self.last_error = ''
            except (OSError, ValueError, TypeError) as error:
                self.last_error = str(error)

    def close(self, timeout=.5):
        with self._condition:
            self._closed = True
            self._condition.notify()
        self._thread.join(timeout)
        return not self._thread.is_alive()
