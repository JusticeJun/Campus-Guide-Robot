"""Keep the current temporary hostname outside Git; never embed control keys."""
import argparse
from contextlib import ExitStack
from pathlib import Path
import re
import signal
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from campus_mission.tunnel_status import publish_tunnel

parser = argparse.ArgumentParser()
parser.add_argument('--port', type=int, default=8080)
args = parser.parse_args()
if not 1 <= args.port <= 65535:
    parser.error('Invalid port')
binary = Path.home()/'.local/share/campus-tools/cloudflared/cloudflared'
process = subprocess.Popen([str(binary), '--no-autoupdate', 'tunnel', '--protocol', 'http2',
                            '--url', f'http://127.0.0.1:{args.port}'],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def stop(*_):
    if process.poll() is None:
        process.terminate()


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
try:
    with ExitStack() as published:
        current_url = None
        for line in process.stdout:
            match = re.search(r'https://[a-z0-9-]+\.trycloudflare\.com(?=\s|\||$)', line)
            if match and current_url != match[0]:
                published.close()
                current_url = match[0]
                published.enter_context(publish_tunnel(current_url, args.port))
            print(line.rstrip(), flush=True)
        code = process.wait()
finally:
    stop()
raise SystemExit(code)
