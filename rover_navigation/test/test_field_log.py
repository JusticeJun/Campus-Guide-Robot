import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

from rover_navigation.field_log import AsyncTrace, SegmentedFile
from rover_navigation import field_bag


def test_segments_preserve_start_and_end_without_overwriting_prior_run(tmp_path):
    for run in range(2):
        sink = SegmentedFile(tmp_path, max_bytes=100, min_free=0)
        for index in range(20):
            sink.write(json.dumps({'run': run, 'index': index}))
        sink.close()
    lines = [json.loads(line) for p in sorted(tmp_path.glob('trace.*.jsonl'))
             for line in p.read_text().splitlines()]
    assert lines == [{'run': run, 'index': index} for run in range(2) for index in range(20)]
    assert all(p.stat().st_size <= 100 for p in tmp_path.iterdir())


def test_async_disk_stall_drops_diagnostics_without_blocking_producer(tmp_path, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    original = SegmentedFile.write

    def slow_write(self, line):
        entered.set()
        release.wait(3.)
        original(self, line)
    monkeypatch.setattr(SegmentedFile, 'write', slow_write)
    trace = AsyncTrace(tmp_path, capacity=2, min_free=0)
    trace.write({'event': 'start'})
    assert entered.wait(1.)
    started = time.monotonic()
    for i in range(100):
        trace.write({'index': i})
    assert time.monotonic()-started < .2
    assert trace.dropped >= 98
    release.set()
    trace.close()
    lines = [json.loads(line) for p in tmp_path.glob('trace.*.jsonl')
             for line in p.read_text().splitlines()]
    assert any(line['logging_dropped'] >= 98 for line in lines)


def test_trace_disk_error_is_reported_and_never_raised_to_callback(tmp_path, monkeypatch):
    monkeypatch.setattr(
        'rover_navigation.field_log.shutil.disk_usage', lambda p: SimpleNamespace(free=0)
    )
    trace = AsyncTrace(tmp_path)
    trace.write({'event': 'start'})
    trace.close()
    assert 'GiB' in trace.error
    assert json.loads((tmp_path/'trace.error.json').read_text())['error'] == trace.error
    trace.write({'event': 'still_does_not_raise'})


def test_nonfinite_sensor_values_remain_valid_json(tmp_path):
    trace = AsyncTrace(tmp_path, min_free=0)
    trace.write({'velocity': float('nan'), 'covariance': [float('inf')]})
    trace.close()
    line = json.loads(next(tmp_path.glob('trace.*.jsonl')).read_text())
    assert line['velocity'] == 'nan' and line['covariance'] == ['inf']


def test_bag_low_disk_never_starts_child(tmp_path, monkeypatch):
    monkeypatch.setattr(field_bag.shutil, 'disk_usage', lambda p: SimpleNamespace(free=0))
    monkeypatch.setattr(field_bag.subprocess, 'Popen', lambda *a, **
                        k: (_ for _ in ()).throw(AssertionError('must not start')))
    assert field_bag.record(['unused'], tmp_path) == 0
    assert json.loads((tmp_path/'bag_status.json').read_text())['reason'] == 'low_disk_space'


def test_bag_shutdown_on_low_disk_signals_only_its_own_recorder(tmp_path, monkeypatch):
    calls = iter([100, 100, 0, 0, 0])
    monkeypatch.setattr(
        field_bag.shutil, 'disk_usage', lambda p: SimpleNamespace(free=next(calls, 0))
    )
    command = [
        sys.executable,
        '-c',
        'import signal,time,sys; signal.signal(signal.SIGINT,lambda '
        '*a:sys.exit(0)); time.sleep(10)',
    ]
    assert field_bag.record(command, tmp_path, min_free=50, interval=.1) == 0
    status = json.loads((tmp_path/'bag_status.json').read_text())
    assert status['state'] == 'stopped' and status['reason'] == 'low_disk_space'
    assert status['returncode'] == 0


def test_recorder_crash_is_evidence_not_navigation_failure(tmp_path):
    assert field_bag.record([sys.executable, '-c', 'raise SystemExit(9)'], tmp_path,
                            min_free=0, interval=.05) == 0
    status = json.loads((tmp_path/'bag_status.json').read_text())
    assert status['returncode'] == 9 and status['state'] == 'exited'


def test_service_wrapper_keeps_exit_and_redacts_token(tmp_path):
    import os
    env = dict(os.environ, CAMPUS_WEB_TOKEN='field-test-secret')
    result = subprocess.run([sys.executable, '-m', 'rover_navigation.field_session',
                             '--root', str(tmp_path), '--no-web-samples', '--',
                             sys.executable, '-c',
                             "print('field-test-secret'); raise SystemExit(7)"],
                            env=env, capture_output=True, text=True, timeout=15.)
    assert result.returncode == 7, result.stderr
    session = next((tmp_path/'navigation').iterdir())
    assert json.loads((session/'session.json').read_text())['state'] == 'finished'
    logs = ''.join(p.read_text() for p in session.glob('service.*.jsonl'))
    assert 'field-test-secret' not in logs and '[secret omitted]' in logs


def test_service_wrapper_reports_helper_failure_even_when_launch_exits_zero(tmp_path):
    import os
    status_path = tmp_path/'process.json'
    env = dict(os.environ, INVOCATION_ID='isolated-startup-test',
               CAMPUS_NAV_PROCESS_STATUS_FILE=str(status_path))
    command = (
        "import json,os; from pathlib import Path; "
        "p=Path(os.environ['CAMPUS_FIELD_SESSION'])/'startup_failure.json'; "
        "p.write_text(json.dumps({'status':'failed','stage':'localization_memory',"
        "'reason':'dictionary incomplete; full repair required'}))")
    result = subprocess.run([sys.executable, '-m', 'rover_navigation.field_session',
                             '--root', str(tmp_path), '--no-web-samples', '--',
                             sys.executable, '-c', command],
                            env=env, capture_output=True, text=True, timeout=15.)
    assert result.returncode == 1, result.stderr
    process = json.loads(status_path.read_text())
    assert process['schema'] == 1 and process['invocation_id'] == 'isolated-startup-test'
    assert process['boot_id'] and process['start_monotonic_ns'] > 0
    assert process['state'] == 'failed' and 'dictionary incomplete' in process['reason']
    assert process['returncode'] == 1
    session = json.loads((Path(process['session'])/'session.json').read_text())
    assert session['child_returncode'] == 0 and session['returncode'] == 1


def test_service_wrapper_forwards_stop_without_leaving_child(tmp_path):
    process = subprocess.Popen([sys.executable, '-m', 'rover_navigation.field_session',
                                '--root', str(tmp_path), '--no-web-samples', '--',
                                sys.executable, '-u', '-c',
                                "import time; print('child-started',flush=True); time.sleep(30)"],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        end = time.monotonic()+8.
        while time.monotonic() < end:
            files = list(tmp_path.glob('navigation/*/service.*.jsonl'))
            if any('child-started' in p.read_text() for p in files):
                break
            time.sleep(.05)
        else:
            raise AssertionError('wrapper child did not start')
        process.send_signal(signal.SIGINT)
        process.communicate(timeout=8.)
        session = next((tmp_path/'navigation').iterdir())
        assert json.loads((session/'session.json').read_text())['state'] == 'finished'
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()


def test_hung_launcher_is_reaped_only_after_its_actions_finish(tmp_path):
    action = (
        "import signal,time; stopped=False\n"
        "def stop(*args):\n"
        "    global stopped\n"
        "    stopped=True\n"
        "signal.signal(signal.SIGINT,stop)\n"
        "print('action-ready',flush=True)\n"
        "while not stopped: time.sleep(0.05)\n"
        "time.sleep(9)\n"
        "print('action-flushed',flush=True)\n"
    )
    launcher = (
        "import os,signal,subprocess,sys,time; "
        "signal.signal(signal.SIGINT,signal.SIG_IGN); "
        "print('launcher-pid',os.getpid(),flush=True); "
        f"subprocess.run([sys.executable,'-c',{action!r}],check=True); time.sleep(60)"
    )
    process = subprocess.Popen([sys.executable, '-m', 'rover_navigation.field_session',
                                '--root', str(tmp_path), '--no-web-samples', '--',
                                sys.executable, '-c', launcher],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    logger = None
    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            logger = next(tmp_path.glob('navigation/*/service.*.jsonl'), None)
            if logger and 'action-ready' in logger.read_text():
                break
            time.sleep(0.05)
        else:
            raise AssertionError('launch action did not start')
        process.send_signal(signal.SIGINT)
        _, errors = process.communicate(timeout=16)
        assert process.returncode == 0, errors
        log = logger.read_text()
        assert log.index('action-flushed') < log.index('launcher_exited_after_actions')
    finally:
        if process.poll() is None:
            import os
            if logger:
                for line in logger.read_text().splitlines():
                    message = json.loads(line).get('line', '')
                    if message.startswith('launcher-pid '):
                        try:
                            os.killpg(int(message.split()[-1]), signal.SIGKILL)
                        except ProcessLookupError:
                            pass
            process.kill()
            process.wait()


def test_review_reports_long_stop_and_missing_data_without_claiming_failure(tmp_path):
    from rover_navigation.field_review import review
    directory = tmp_path/'trace'
    directory.mkdir()
    lines = []
    for second in range(5):
        samples = {
            '/navigation/status': {'rx_age_s': 0.0, 'status': 'obstacle_wait'},
            '/odom': {'rx_age_s': 0.0, 'vx': 0.0},
            '/navigate_through_poses/_action/status': {
                'rx_age_s': 0.0,
                'goals': [{'status': 2}],
            },
        }
        lines.append(json.dumps({'time_ns': (100+second)*10**9, 'samples': samples}))
    (directory/'trace.000000.jsonl').write_text('\n'.join(lines)+'\n')
    data = review(tmp_path)
    assert data['stops_over_2s'][0]['duration_s'] == 4.
    assert data['stops_over_2s'][0]['reason_at_start'] == 'obstacle_wait'
    assert data['warnings'] and 'intentional' in data['interpretation']
