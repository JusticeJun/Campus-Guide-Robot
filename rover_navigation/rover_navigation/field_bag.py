"""Own only a rosbag recorder; disk exhaustion must never terminate navigation."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from rover_navigation.field_log import MIN_FREE_BYTES


def record(command, directory, *, min_free=MIN_FREE_BYTES, interval=2.):
    directory = Path(directory)
    status = {'started_ns': time.time_ns(), 'state': 'starting', 'command': command}
    path = directory/'bag_status.json'

    def save():
        try:
            path.write_text(json.dumps(status, indent=2))
        except OSError:
            pass

    if shutil.disk_usage(directory).free < min_free:
        status.update(state='not_started', reason='low_disk_space')
        save()
        return 0
    process = subprocess.Popen(command, start_new_session=True)
    requested = False
    deadline = None

    def stop(signum, frame):
        nonlocal requested, deadline
        requested = True
        if deadline is None:
            deadline = time.monotonic()+15.
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)

    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    status.update(state='recording', pid=process.pid)
    save()
    try:
        while process.poll() is None:
            if not requested and shutil.disk_usage(directory).free < min_free:
                status['reason'] = 'low_disk_space'
                save()
                stop(signal.SIGINT, None)
            if deadline is not None and time.monotonic() >= deadline:
                os.killpg(process.pid, signal.SIGKILL)
                status['forced_shutdown'] = True
                break
            time.sleep(interval)
        process.wait()
    finally:
        if process.poll() is None:
            stop(signal.SIGINT, None)
            try:
                process.wait(timeout=15.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        status.update(state='stopped' if requested else 'exited', ended_ns=time.time_ns(),
                      returncode=process.returncode)
        save()
    return 0  # Diagnostic child status is evidence, not navigation authority.


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--directory', required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('recorder command required')
    raise SystemExit(record(command, args.directory))


if __name__ == '__main__':
    main()
