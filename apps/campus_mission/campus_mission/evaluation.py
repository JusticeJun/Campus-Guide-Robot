"""Optional, bounded diagnostic evidence. Never participates in mission decisions."""
import base64
from contextvars import ContextVar
import hashlib
import io
import json
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import queue
import re
import threading
import time

context = ContextVar('evaluation_context', default={})
active_recorder = ContextVar('evaluation_recorder', default=None)


def source_revision():
    """Fingerprint local uncommitted implementation too, without reading secrets."""
    root = Path(__file__).resolve().parents[3]
    digest = hashlib.sha256()
    for directory in ('apps/campus_mission/campus_mission', 'rover_navigation/rover_navigation',
                      'rover_navigation/config', 'rover_navigation/launch',
                      'rover_navigation/behavior_trees', 'ackermann_rpp/src',
                      'ackermann_planner/src', 'localization_recovery_bt/src'):
        for p in sorted((root/directory).rglob('*')):
            if p.is_file() and p.suffix in ('.py', '.yaml', '.xml', '.cpp', '.hpp'):
                digest.update(str(p.relative_to(root)).encode()); digest.update(p.read_bytes())
    return digest.hexdigest()


def clean(value, depth=0):
    if depth > 12:
        return '[depth limit]'
    if isinstance(value, dict):
        return {str(k): ('[omitted]' if str(k).lower() in {
            'authorization', 'api_key', 'token', 'access_token', 'jpeg', 'image_url',
            'images', 'reasoning', 'thinking', 'password',
        } else clean(v, depth+1)) for k, v in list(value.items())[:100]}
    if isinstance(value, (list, tuple)):
        return [clean(v, depth+1) for v in value[:100]]
    if isinstance(value, str):
        for key in ('OPENAI_API_KEY', 'OLLAMA_API_KEY', 'CAMPUS_WEB_TOKEN'):
            secret = os.environ.get(key)
            if secret:
                value = value.replace(secret, '[secret omitted]')
        value = re.sub(r'data:image/[^\s"\']+', '[image omitted]', value)
        value = re.sub(r'(?i)bearer\s+\S+|sk-[A-Za-z0-9_-]{12,}', '[secret omitted]', value)
        return value[:16000]
    if value is None or isinstance(value, (bool, int, float)):
        return value
    return str(value)[:200]


class EvaluationRecorder:
    """16 MiB JSONL + 16 MiB thumbnails, 14 days, bounded nonblocking queue."""
    def __init__(self, root, enabled=None, max_bytes=4*1024*1024, backups=3,
                 image_bytes=16*1024*1024, days=14):
        self.root = Path(root)
        self.archive = bool(os.environ.get('CAMPUS_FIELD_WEB_ROOT'))
        archive_error = 0
        if self.archive:
            try:
                from rover_navigation.field_log import new_session
                self.root = new_session(os.environ['CAMPUS_FIELD_WEB_ROOT'], kind='')
            except (OSError, ImportError):
                self.archive = False
                archive_error = 1
        self.enabled = (os.environ.get('CAMPUS_EVALUATION_LOG', 'true').lower() == 'true'
                        if enabled is None else enabled)
        self.max_bytes, self.backups = max_bytes, backups
        self.image_bytes, self.days = image_bytes, days
        self.queue = queue.Queue(maxsize=32)
        self.thread = None
        self.dropped = 0
        self.errors = archive_error
        self.closed = False
        try:
            self.revision = source_revision() if self.enabled else None
        except OSError:
            self.revision = 'unavailable'

    def record(self, event, **fields):
        if not self.enabled or self.closed:
            return
        try:
            item = clean({'version': 1, 'time_ns': time.time_ns(),
                          'source_revision': self.revision,
                          'logging_dropped': self.dropped, 'logging_errors': self.errors,
                          **context.get(), 'event': event, **fields})
            line = json.dumps(item, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
            if len(line.encode()) > 60*1024:
                item['payload_truncated'] = True
                item['details'] = str(clean(fields))[:12000]
                for k in fields:
                    item.pop(k, None)
                line = json.dumps(item, ensure_ascii=False, separators=(',', ':'))
            self._enqueue(('event', line))
        except Exception:
            self.errors += 1

    def photo(self, jpeg):
        """Keep a bounded review thumbnail, never a base64 image in JSONL."""
        if not self.enabled or self.closed or not isinstance(jpeg, str):
            return None
        if len(jpeg) > 3*1024*1024:
            self.record('image_omitted', reason='input exceeds review image budget')
            return None
        try:
            name = hashlib.sha256(jpeg.encode()).hexdigest() + '.jpg'
            self._enqueue(('photo', (name, jpeg)))
            return 'images/'+name
        except Exception:
            self.errors += 1
            return None

    def _enqueue(self, item):
        if self.thread is None:
            self.thread = threading.Thread(target=self._work, name='evaluation-writer', daemon=True)
            self.thread.start()
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def _prune(self):
        if self.archive:
            return  # Field-test evidence is deleted only by the operator.
        cutoff = time.time() - self.days*86400
        for p in self.root.glob('events.jsonl*'):
            if p.is_file() and p.stat().st_mtime < cutoff:
                p.unlink()
        images = sorted((self.root/'images').glob('*.jpg'), key=lambda p:p.stat().st_mtime)
        total = sum(p.stat().st_size for p in images)
        for p in images:
            size = p.stat().st_size
            if p.stat().st_mtime < cutoff or total > self.image_bytes:
                p.unlink(); total -= size

    def _work(self):
        handler = None
        try:
            self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
            (self.root/'images').mkdir(exist_ok=True, mode=0o700)
            self._prune()
            if self.archive:
                from rover_navigation.field_log import SegmentedFile
                handler = SegmentedFile(self.root, 'events')
            else:
                handler = RotatingFileHandler(self.root/'events.jsonl', maxBytes=self.max_bytes,
                                              backupCount=self.backups, encoding='utf-8', delay=True)
            prune_at = time.monotonic()
            while True:
                item = self.queue.get()
                try:
                    if item is None:
                        break
                    kind, value = item
                    if kind == 'event':
                        if self.archive:
                            handler.write(value)
                            continue
                        encoded_bytes = len((value+'\n').encode('utf-8'))
                        if encoded_bytes >= self.max_bytes:
                            self.dropped += 1
                            continue
                        if handler.stream is None:
                            handler.stream = handler._open()
                        # RotatingFileHandler counts characters, which undercounts
                        # Korean UTF-8. Enforce the actual on-disk byte budget.
                        if handler.stream.tell()+encoded_bytes > self.max_bytes:
                            handler.doRollover()
                            if handler.stream is None:
                                handler.stream = handler._open()
                        handler.stream.write(value+'\n'); handler.flush()
                    else:
                        if self.archive:
                            import shutil
                            from rover_navigation.field_log import MIN_FREE_BYTES
                            if shutil.disk_usage(self.root).free < MIN_FREE_BYTES:
                                raise OSError('Low disk space; field image omitted')
                        from PIL import Image
                        name, jpeg = value
                        with Image.open(io.BytesIO(base64.b64decode(jpeg, validate=True))) as img:
                            img.thumbnail((640, 640))
                            img.convert('RGB').save(self.root/'images'/name, quality=65)
                        self._prune()
                    if time.monotonic()-prune_at > 300:
                        # Close before removing an expired current log.
                        handler.close(); self._prune(); prune_at=time.monotonic()
                except Exception:
                    self.errors += 1
                finally:
                    self.queue.task_done()
        except Exception:
            self.errors += 1
        finally:
            if handler:
                handler.close()

    def close(self):
        self.closed = True
        if self.thread and self.thread.is_alive():
            try:
                self.queue.put(None, timeout=1)
                self.thread.join(timeout=3)
            except queue.Full:
                self.dropped += 1


def record(owner, event, **fields):
    recorder = getattr(owner, 'evaluation', None)
    if recorder:
        recorder.record(event, **fields)
