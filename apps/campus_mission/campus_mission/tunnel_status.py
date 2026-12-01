"""Publish a quick-tunnel URL only while its launcher holds the kernel lock."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import tempfile


QUICK_URL = re.compile(r'https://[a-z0-9-]+\.trycloudflare\.com')


def _path():
    return Path.home()/'.local/state/campus-rover/public-url'


@contextmanager
def publish_tunnel(url, port):
    if not QUICK_URL.fullmatch(url) or not 1 <= port <= 65535:
        raise ValueError('Invalid quick tunnel endpoint')
    path = _path()
    path.parent.mkdir(parents=True, exist_ok=True)
    # Lock a fresh inode before publishing. A restart must never make yesterday's
    # URL look active, even for a reader racing the first announcement.
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.public-url-', delete=False) as file:
        temporary = Path(file.name)
        try:
            fcntl.flock(file, fcntl.LOCK_EX)
            file.write(json.dumps({'url':url, 'port':port}).encode('ascii'))
            file.flush()
            os.replace(temporary, path)
            yield
        finally:
            # This descriptor owns precisely this announcement, even if a
            # successor already replaced the path. SIGKILL releases the lock too.
            file.truncate(0)
            temporary.unlink(missing_ok=True)


def active_tunnel_url(port=8080):
    try:
        with _path().open('rb') as file:
            try:
                fcntl.flock(file, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                record = json.loads(file.read(512))
                if isinstance(record, dict) and record.get('port') == port:
                    url = record.get('url')
                    if isinstance(url, str) and QUICK_URL.fullmatch(url):
                        return url
            # A shared lock means the owner has gone, including old plain-text
            # files and abrupt exits which left an intact record on disk.
    except (OSError, ValueError):
        pass
    return None


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Print the active external URL for a local port.')
    parser.add_argument('--port', type=int, default=8080)
    print(active_tunnel_url(parser.parse_args().port) or '')
