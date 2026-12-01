"""Persist actual accepted observations as hints without blocking live driving."""
import json
import threading
import time

import pytest

from rover_navigation.startup_pose import (
    LastLocalizationWriter, load_last_localization, map_identity, save_last_localization,
)


@pytest.fixture
def saved(tmp_path):
    database, occupancy = tmp_path/'map.db', tmp_path/'map.yaml'
    database.write_bytes(b'original immutable map')
    occupancy.write_text('resolution: .05\norigin: [0, 0, 0]\n')
    identity = map_identity(database, occupancy)
    filename = tmp_path/'state'/'last-localization.json'
    now = time.time_ns()
    capture = now-2_000_000_000
    pose = [20., -4., 0., 0., 0., -.8]
    evidence = {'frame_id': 'odom', 'captured_stamp_ns': capture,
                'pose_at_capture': [2., 0., -.3], 'traveled_during_processing_m': .6}
    save_last_localization(filename, identity, pose, capture, now, evidence)
    return filename, database, occupancy, identity, capture, now, pose


def test_loads_only_original_accepted_capture_pose_and_keeps_odometry_as_evidence(saved):
    filename, database, occupancy, _, capture, now, pose = saved
    value, diagnostic = load_last_localization(filename, database, occupancy)
    assert list(map(float, value.split())) == pose
    assert 'search hint' in diagnostic
    data = json.loads(filename.read_text())
    assert data['captured_stamp_ns'] == capture and data['received_at_ns'] == now
    assert data['odometry_evidence']['pose_at_capture'] == [2., 0., -.3]
    assert data['pose'] != data['odometry_evidence']['pose_at_capture']
    assert len(filename.read_bytes()) < 2048


@pytest.mark.parametrize('change', ['database', 'occupancy', 'evidence', 'frame', 'pose',
                                    'timestamp', 'future', 'version', 'malformed', 'oversized'])
def test_wrong_map_unverified_pose_and_invalid_records_cannot_become_search_hints(saved, change):
    filename, database, occupancy, _, _, _, _ = saved
    data = json.loads(filename.read_text())
    if change == 'database':
        database.write_bytes(b'another map identity')
    elif change == 'occupancy':
        occupancy.write_text('origin: [100, 100, 0]\n')
    elif change == 'evidence':
        data['evidence'] = 'latest_unverified_odometry'
    elif change == 'frame':
        data['frame_id'] = 'odom'
    elif change == 'pose':
        data['pose'][0] = float('nan')
    elif change == 'timestamp':
        data['captured_stamp_ns'] = True
    elif change == 'future':
        data['captured_stamp_ns'] = data['received_at_ns']+2_000_000_000
    elif change == 'version':
        data['hint_version'] = True
    elif change == 'malformed':
        filename.write_text('{broken')
    else:
        filename.write_text(' '*17000)
    if change not in ('malformed', 'oversized'):
        filename.write_text(json.dumps(data))
    assert load_last_localization(filename, database, occupancy)[0] == ''


def test_failed_atomic_replace_preserves_previous_observation_and_removes_temporary_file(
    saved, monkeypatch
):
    filename, _, _, identity, capture, now, pose = saved
    previous = filename.read_bytes()

    def fail(*args):
        raise OSError('simulated flash failure')
    monkeypatch.setattr('rover_navigation.startup_pose.os.replace', fail)
    with pytest.raises(OSError, match='flash'):
        save_last_localization(filename, identity, pose, capture+1, now)
    assert filename.read_bytes() == previous
    assert not list(filename.parent.glob('*.tmp'))


def test_delayed_previous_process_cannot_overwrite_a_newer_capture(saved):
    filename, _, _, identity, capture, now, pose = saved
    previous = filename.read_bytes()
    assert not save_last_localization(filename, identity, [100., 20., 0., 0., 0., 0.],
                                      capture-1, now+1)
    assert filename.read_bytes() == previous


def test_save_uses_startup_identity_cache_without_reopening_any_map_file(saved, monkeypatch):
    filename, database, occupancy, identity, capture, now, pose = saved
    database.unlink()
    occupancy.unlink()

    def forbidden(*args):
        raise AssertionError('map identity must be cached before driving')
    monkeypatch.setattr('rover_navigation.startup_pose.map_identity', forbidden)
    assert save_last_localization(filename, identity, pose, capture+1, now+1)
    assert json.loads(filename.read_text())['captured_stamp_ns'] == capture+1


def test_background_flash_write_cannot_block_submission_and_queue_keeps_latest_only(
    saved, monkeypatch
):
    filename, _, _, identity, capture, now, pose = saved
    entered, release = threading.Event(), threading.Event()
    written = []
    main_thread = threading.current_thread()

    def slow_write(filename, source, pose, stamp, received, odometry):
        assert threading.current_thread() is not main_thread
        written.append(stamp)
        if len(written) == 1:
            entered.set()
            assert release.wait(2.)
        return True
    monkeypatch.setattr('rover_navigation.startup_pose.save_last_localization', slow_write)
    writer = LastLocalizationWriter(filename, identity)
    try:
        assert writer.submit(pose, capture, now)
        assert entered.wait(2.)
        assert writer.submit(pose, capture+1, now+1)
        assert writer.submit(pose, capture+2, now+2)
        assert not writer.submit(pose, capture+1, now+3)
        release.set()
        assert writer.close(2.)
        assert written == [capture, capture+2]
        assert writer.last_saved_stamp_ns == capture+2
        assert not writer.last_error
    finally:
        release.set()
        writer.close(2.)
