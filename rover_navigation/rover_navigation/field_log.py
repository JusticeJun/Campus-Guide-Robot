"""Passive, nonblocking field evidence; segments are never expired or overwritten."""
import json
import os
from pathlib import Path
import queue
import shutil
import threading
import time

MIN_FREE_BYTES = 5 * 1024**3


def json_safe(value):
    if isinstance(value, float) and not -float('inf') < value < float('inf'):
        return str(value)
    if isinstance(value, dict):
        return {str(k): json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


class SegmentedFile:
    """Single writer, bounded segment size; preserve every completed segment."""

    def __init__(self, directory, stem='trace', max_bytes=32*1024**2,
                 min_free=MIN_FREE_BYTES):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.stem, self.max_bytes, self.min_free = stem, max_bytes, min_free
        self.stream = None
        self.index = 0
        self.check_at = 0.

    def write(self, line):
        encoded = (line.rstrip('\n') + '\n').encode('utf-8')
        if len(encoded) > self.max_bytes:
            raise ValueError('Diagnostic record exceeds segment size')
        if time.monotonic() >= self.check_at:
            self.check_at = time.monotonic() + 1.
            if shutil.disk_usage(self.directory).free < self.min_free:
                raise OSError('Field logging stopped: less than 5 GiB free')
        if self.stream is None or self.stream.tell()+len(encoded) > self.max_bytes:
            self.close()
            while True:
                path = self.directory / f'{self.stem}.{self.index:06d}.jsonl'
                self.index += 1
                try:
                    self.stream = path.open('xb')
                    break
                except FileExistsError:
                    continue
        self.stream.write(encoded)
        self.stream.flush()

    def close(self):
        if self.stream:
            self.stream.close()
            self.stream = None


class AsyncTrace:
    """Disk stalls never block the ROS callback; losses are explicitly counted."""

    def __init__(self, directory, stem='trace', *, capacity=256, **options):
        self.directory = Path(directory)
        self.stem, self.options = stem, options
        self.queue = queue.Queue(maxsize=capacity)
        self.closed = threading.Event()
        self.dropped = 0
        self.error = ''
        self.written = 0
        self.thread = threading.Thread(target=self._work, daemon=True, name='field-log-writer')
        self.thread.start()

    def write(self, value):
        if self.closed.is_set() or self.error:
            self.dropped += 1
            return
        try:
            self.queue.put_nowait(value)
        except queue.Full:
            self.dropped += 1

    def _work(self):
        sink = None
        try:
            sink = SegmentedFile(self.directory, self.stem, **self.options)
            while not self.closed.is_set() or not self.queue.empty():
                try:
                    value = self.queue.get(timeout=.1)
                except queue.Empty:
                    continue
                try:
                    sink.write(
                        json.dumps(
                            json_safe({**value, 'logging_dropped': self.dropped}),
                            ensure_ascii=False,
                            separators=(',', ':'),
                            allow_nan=False,
                        )
                    )
                    self.written += 1
                finally:
                    self.queue.task_done()
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
            # A small status file survives bag/trace termination on low space.
            try:
                (self.directory/f'{self.stem}.error.json').write_text(json.dumps({
                    'time_ns': time.time_ns(), 'error': self.error, 'dropped': self.dropped}))
            except OSError:
                pass
        finally:
            if sink:
                sink.close()

    def close(self):
        self.closed.set()
        self.thread.join(timeout=2.)


def new_session(root, kind='navigation'):
    from datetime import datetime, timezone
    import uuid
    session = Path(root).expanduser()/kind/(
        datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')+'_'+uuid.uuid4().hex[:6])
    session.mkdir(parents=True, mode=0o700)
    return session


def redact(text):
    for key in ('CAMPUS_WEB_TOKEN', 'OPENAI_API_KEY', 'OLLAMA_API_KEY'):
        secret = os.environ.get(key)
        if secret:
            text = text.replace(secret, '[secret omitted]')
    return text
