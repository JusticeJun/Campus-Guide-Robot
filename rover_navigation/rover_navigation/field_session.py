"""Launch/service evidence wrapper. Never arms, sends goals, or publishes motion."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import urllib.request
import zipfile

from rover_navigation.field_log import AsyncTrace, MIN_FREE_BYTES, new_session, redact


def process_status_path():
    override = os.environ.get('CAMPUS_NAV_PROCESS_STATUS_FILE')
    if override:
        return Path(override).expanduser()
    # Standalone diagnostic wrappers must not replace a managed invocation's
    # status. systemd supplies this unique id to the actual service process.
    if os.environ.get('INVOCATION_ID'):
        return Path.home()/'.local/state/campus-rover/navigation-process.json'
    return None


def write_process_status(path, value):
    if path is None:
        return
    try:
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        temporary = path.with_name(path.name + '.partial')
        temporary.write_text(redact(json.dumps(value, ensure_ascii=False, indent=2)))
        os.replace(temporary, path)
    except OSError:
        pass  # Diagnostic status must not hide the actual process exit.


def source_snapshot(session, source):
    """Archive actual uncommitted implementation, excluding secrets and generated data."""
    folders = ('rover_navigation', 'rover_camera', 'ackermann_rpp', 'ackermann_planner',
               'localization_recovery_bt', 'apps/campus_mission/campus_mission',
               'apps/campus_mission/deploy', 'apps/campus_mission/web/src')
    extensions = {'.py', '.yaml', '.xml', '.cpp', '.hpp', '.h', '.sh', '.rviz',
                  '.jsx', '.js', '.css', '.html', '.toml', '.cfg'}
    identity = {}
    # Source is small; no DB hashing or sensor data copies in the launch path.
    with zipfile.ZipFile(session/'source.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for folder in folders:
            for path in sorted((source/folder).rglob('*')):
                if not path.is_file() or (path.suffix not in extensions and path.name !=
                                          'CMakeLists.txt') or '__pycache__' in path.parts:
                    continue
                content = path.read_bytes()
                name = str(path.relative_to(source))
                identity[name] = hashlib.sha256(content).hexdigest()
                archive.writestr(name, content)
    (session/'source.sha256.json').write_text(json.dumps(identity, indent=2))


def sample_web(session, stop, trace):
    """Reuse existing 640x480 web preview, one frame/2s; no new camera subscriber."""
    port = int(os.environ.get('CAMPUS_WEB_PORT', '8080'))
    base = f'http://127.0.0.1:{port}'
    token = os.environ.get('CAMPUS_WEB_TOKEN', '')
    headers = {'Authorization': 'Bearer '+token} if token else {}
    import shutil
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    (session/'camera').mkdir(exist_ok=True)
    previous_stamp = None
    while not stop.is_set():
        if shutil.disk_usage(session).free < MIN_FREE_BYTES:
            trace.write({'event': 'web_sampling_stopped', 'time_ns': time.time_ns(),
                         'reason': 'low_disk_space'})
            return
        for endpoint in ('/api/state', '/api/camera.jpg'):
            if stop.is_set():
                break
            try:
                with opener.open(
                    urllib.request.Request(base + endpoint, headers=headers), timeout=2.0
                ) as response:
                    data = response.read(4*1024**2+1)
                    if len(data) > 4*1024**2:
                        raise ValueError('Web diagnostic response exceeds limit')
                    now = time.time_ns()
                    if endpoint.endswith('.jpg'):
                        stamp = response.headers.get('X-Capture-Time')
                        if stamp == previous_stamp:
                            continue
                        previous_stamp = stamp
                        if not data.startswith(b'\xff\xd8'):
                            raise ValueError('Expected JPEG preview')
                        filename = f'camera/{now}.jpg'
                        (session/filename).write_bytes(data)
                        trace.write(
                            {
                                'event': 'camera',
                                'time_ns': now,
                                'capture_ros_s': stamp,
                                'file': filename,
                                'note': 'preview; use bag TF at capture time',
                            }
                        )
                    else:
                        state = json.loads(redact(data.decode()))
                        # Exclude public URL, unrelated past conversations and full history.
                        trace.write({'event': 'web_state', 'time_ns': now,
                                     **{key: state.get(key) for key in
                                        ('rover', 'active', 'edge', 'startup')}})
            except Exception as exc:
                trace.write({'event': 'web_sampling_error', 'time_ns': time.time_ns(),
                             'endpoint': endpoint, 'error': redact(str(exc))})
        stop.wait(2.)


def launch_actions_exited(launcher_pid):
    """Check the launched session for living processes other than its leader."""
    for process in Path('/proc').iterdir():
        if not process.name.isdecimal() or int(process.name) == launcher_pid:
            continue
        try:
            stat = (process/'stat').read_text()
        except (FileNotFoundError, ProcessLookupError):
            continue
        # The parenthesized command can contain spaces and closing brackets.
        state, _, _, session, *_ = stat[stat.rfind(')')+1:].split()
        if int(session) == launcher_pid and state not in ('Z', 'X'):
            return False
    return True


def run(command, root, *, web_samples=True):
    started_monotonic_ns = time.monotonic_ns()
    session = new_session(root)
    trace = AsyncTrace(session, 'service')
    stop = threading.Event()
    env = dict(os.environ, CAMPUS_FIELD_SESSION=str(session), ROS_LOG_DIR=str(session/'ros'))
    manifest = {'version': 1, 'start_time_ns': time.time_ns(), 'command': command,
                'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                'environment': {k: os.environ.get(k) for k in
                                ('ROS_DISTRO', 'RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID')},
                'pid': os.getpid(), 'state': 'running',
                'camera': 'web preview up to 0.5Hz; no raw RGB-D recording by default'}
    manifest_path = session/'session.json'
    manifest_path.write_text(redact(json.dumps(manifest, indent=2)))
    status_path = process_status_path()
    process_state = {'schema': 1, 'invocation_id': os.environ.get('INVOCATION_ID', ''),
                     'boot_id': manifest['boot_id'], 'start_monotonic_ns': started_monotonic_ns,
                     'session': str(session.resolve()), 'start_time_ns': manifest['start_time_ns'],
                     'pid': os.getpid(), 'state': 'starting', 'reason': '', 'returncode': None}
    write_process_status(status_path, process_state)
    print(f'Field test evidence: {session}', flush=True)

    def snapshot():
        try:
            source_snapshot(session, Path.home()/'ros2_ws/src')
        except Exception as exc:
            trace.write({'event': 'source_snapshot_error', 'error': str(exc)})
    snapshot_thread = threading.Thread(target=snapshot, daemon=True)
    snapshot_thread.start()
    if web_samples:
        threading.Thread(target=sample_web, args=(session, stop, trace), daemon=True).start()
    # Journal worker must be interruptible even when no journal lines arrive.
    journal = subprocess.Popen(['journalctl', '--user', '--follow', '--since', 'now',
                                '--output=short-iso-precise', '--unit=campus-web.service',
                                '--unit=campus-ai.service'], stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)

    def read_output(stream, event):
        for line in stream:
            trace.write({'event': event, 'time_ns': time.time_ns(), 'line': redact(line.rstrip())})
    journal_thread = threading.Thread(
        target=read_output, args=(journal.stdout, 'journal'), daemon=True
    )
    journal_thread.start()
    child = subprocess.Popen(command, env=env, start_new_session=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    process_state.update(state='running')
    write_process_status(status_path, process_state)
    output_thread = threading.Thread(
        target=read_output, args=(child.stdout, 'navigation_output'), daemon=True
    )
    output_thread.start()
    handlers = {}
    requested_stop = False
    forwarded_at = None
    empty_checks = 0
    launcher_stuck = False

    def interrupt(signum, frame):
        nonlocal requested_stop
        requested_stop = True

    for sig in (signal.SIGTERM, signal.SIGINT):
        handlers[sig] = signal.signal(sig, interrupt)
    try:
        while True:
            if requested_stop and forwarded_at is None:
                forwarded_at = time.monotonic()
                try:
                    os.killpg(child.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
            try:
                code = child.wait(timeout=0.5)
                break
            except subprocess.TimeoutExpired:
                if forwarded_at is None or time.monotonic() - forwarded_at < 8.0:
                    continue
                # Keep the launch shutdown grace for active recorders,
                # dictionary writes and other children. Only reap a launcher
                # that outlived all of the actions in its own session.
                try:
                    empty_checks = empty_checks + 1 if launch_actions_exited(child.pid) else 0
                except (OSError, ValueError):
                    empty_checks = 0
                if empty_checks >= 2:
                    launcher_stuck = True
                    trace.write(
                        {
                            'event': 'launcher_exited_after_actions',
                            'time_ns': time.time_ns(),
                            'reason': 'requested shutdown; no live launch actions remain',
                        }
                    )
                    child.kill()
                    code = child.wait()
                    break
    finally:
        stop.set()
        journal.terminate()
        try:
            journal.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            journal.kill()
        output_thread.join(timeout=1.)
        journal_thread.join(timeout=1.)
        snapshot_thread.join(timeout=2.)
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        failure = {}
        try:
            failure = json.loads((session/'startup_failure.json').read_text())
        except (OSError, ValueError):
            pass
        # ROS launch's requested Shutdown can return 0 even when a required
        # initialization helper failed. Keep that causal failure for systemd
        # and the currently pending web preparation.
        if failure.get('status') == 'failed':
            code = child.returncode or 1
            reason = str(failure.get('reason') or 'Navigation initialization failed')
        else:
            code = 0 if launcher_stuck else child.returncode
            reason = '' if code == 0 else f'Navigation process exited with status {code}'
        process_state.update(state='failed' if code else 'stopped', reason=reason,
                             returncode=code, end_time_ns=time.time_ns())
        write_process_status(status_path, process_state)
        trace.write({'event': 'session_end',
                     'time_ns': time.time_ns(),
                     'returncode': child.returncode})
        trace.close()
        manifest.update(state='finished', end_time_ns=time.time_ns(), returncode=code,
                        child_returncode=child.returncode,
                        logging_dropped=trace.dropped, logging_error=trace.error)
        try:
            manifest_path.write_text(redact(json.dumps(manifest, indent=2)))
            from rover_navigation.field_review import review
            (session / 'summary.json').write_text(
                json.dumps(review(session), ensure_ascii=False, indent=2)
            )
        except (OSError, ValueError, KeyError):
            pass
    return code


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', default=str(Path.home()/'ros2_ws/field_tests'))
    parser.add_argument('--no-web-samples', action='store_true')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command:
        parser.error('command required after --')
    raise SystemExit(run(command, args.root, web_samples=not args.no_web_samples))


if __name__ == '__main__':
    main()
