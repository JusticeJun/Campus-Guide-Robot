"""RTAB checkpoint selection must preserve map payload and recover atomically."""

import sqlite3
import struct
import shutil
import sys
import zlib

import pytest

from rover_navigation.localization_memory import (
    global_nodes,
    main,
    optimized_positions,
    rebuild_global_cache,
    restore_reverse_links,
    seed_working_memory,
)


def matrix(values, scalar, kind):
    return (zlib.compress(struct.pack('<' + scalar * len(values), *values))
            + struct.pack('<iii', 1, len(values), kind))


def fixture_db(path):
    ids = list(range(1, 81))
    poses = []
    for node in ids:
        x = node / 10 if node <= 40 else 100 + node
        poses.extend([1, 0, 0, x, 0, 1, 0, 0, 0, 0, 1, 0])
    with sqlite3.connect(path) as db:
        db.executescript('''
            CREATE TABLE Admin(version TEXT,opt_ids BLOB,opt_poses BLOB,dictionary_index BLOB);
            CREATE TABLE Node(id INTEGER PRIMARY KEY, weight INTEGER, pose BLOB,time_enter TEXT);
            CREATE TABLE Word(id INTEGER PRIMARY KEY,descriptor BLOB,time_enter TEXT);
            CREATE TABLE Feature(node_id INTEGER,word_id INTEGER,descriptor BLOB);
            CREATE TABLE Info(dictionary_size INTEGER,time_enter TEXT);
            CREATE TABLE Link(from_id INTEGER,to_id INTEGER,type INTEGER,
                              transform BLOB,information_matrix BLOB,user_data BLOB);
            CREATE TABLE Data(id INTEGER,image BLOB);
            INSERT INTO Info VALUES(80,'2026-10-22 10:00:00');
        ''')
        db.execute('INSERT INTO Admin VALUES(?,?,?,?)',
                   ('0.23.7', matrix(ids, 'i', 4), matrix(poses, 'f', 5), b'old index'))
        for node in ids:
            # Raw odometry pose is deliberately different from optimized map pose.
            db.execute('INSERT INTO Node VALUES(?,0,?,?)',
                       (node, b'wrong session-local coordinates', '2026-10-22 10:00:00'))
            db.execute('INSERT INTO Word VALUES(?,?,?)',
                       (node, b'descriptor', '2026-10-22 10:00:00'))
            db.execute('INSERT INTO Feature VALUES(?,?,?)', (node, node, b'local descriptor'))
            transform = struct.pack('<12f', 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0)
            information = struct.pack('<36d', *[float(i % 7 == 0) for i in range(36)])
            for a, b in ((node, node + 1), (node + 1, node)):
                db.execute('INSERT INTO Link VALUES(?,?,0,?,?,NULL)',
                           (a, b, transform, information))
            db.execute('INSERT INTO Data VALUES(?,?)', (node, b'image depth calibration'))


def payload(path):
    with sqlite3.connect(path) as db:
        return [db.execute(sql).fetchall() for sql in (
            'SELECT id,weight,pose FROM Node', 'SELECT id,descriptor FROM Word',
            'SELECT * FROM Feature', 'SELECT * FROM Link WHERE type!=7', 'SELECT * FROM Data')]


def test_local_checkpoint_retains_entire_map_and_can_be_reseeded(tmp_path):
    path = tmp_path / 'private.db'
    fixture_db(path)
    before = payload(path)
    with sqlite3.connect(path) as db:
        graph = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
    report = seed_working_memory(path, [0] * 6, graph=graph)
    assert report['seeded'] and report['nodes'] == 40 and report['words'] == 40
    assert report['reference_priors'] == 80
    assert payload(path) == before
    with sqlite3.connect(path) as db:
        selected = db.execute('SELECT id FROM Node WHERE time_enter>= '
                              '(SELECT max(time_enter) FROM Info)').fetchall()
        assert selected == [(i,) for i in range(1, 41)]
        assert db.execute('SELECT dictionary_index FROM Admin').fetchone() == (None,)
        poses = optimized_positions(*db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone())
        assert len(poses) == 40 and poses[40] == (4, 0, 0)
        reference = db.execute('SELECT transform FROM Link WHERE type=7 AND from_id=80').fetchone()
        assert struct.unpack('<12f', reference[0])[3] == 180
    assert seed_working_memory(path, [0] * 6, graph=graph) == report
    assert payload(path) == before


@pytest.mark.parametrize('damage', [
    'UPDATE Admin SET opt_ids=NULL,opt_poses=NULL',
    'DELETE FROM Word WHERE id=1',
])
def test_unusable_checkpoint_falls_back_without_partial_changes(tmp_path, damage):
    path = tmp_path / 'private.db'
    fixture_db(path)
    with sqlite3.connect(path) as db:
        db.execute(damage)
    before = path.read_bytes()
    assert not seed_working_memory(path, [0] * 6)['seeded']
    assert path.read_bytes() == before


def test_failure_rolls_back_all_membership_updates(tmp_path):
    path = tmp_path / 'private.db'
    fixture_db(path)
    with sqlite3.connect(path) as db:
        db.execute("CREATE TRIGGER fail_update BEFORE UPDATE ON Word "
                   "BEGIN SELECT RAISE(ABORT, 'test failure'); END")
    before = path.read_bytes()
    with pytest.raises(sqlite3.IntegrityError, match='test failure'):
        seed_working_memory(path, [0] * 6)
    assert path.read_bytes() == before


def test_pose_decoder_rejects_bad_matrix():
    with pytest.raises(ValueError):
        optimized_positions(matrix([1, 1], 'i', 4), matrix([0] * 24, 'f', 5))
    with pytest.raises(ValueError):
        optimized_positions(matrix([1], 'i', 4), matrix([float('nan')] * 12, 'f', 5))


def test_incomplete_global_checkpoint_falls_back_before_seeding(tmp_path):
    path = tmp_path / 'private.db'
    fixture_db(path)
    with sqlite3.connect(path) as db:
        ids, poses = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        # A far node is absent from the optimized checkpoint, even though the
        # start neighborhood is complete. It must not fail only upon retrieval.
        ids_raw, poses_raw = zlib.decompress(ids)[:-4], zlib.decompress(poses)[:-48]
        db.execute('UPDATE Admin SET opt_ids=?,opt_poses=?', (
            zlib.compress(ids_raw) + struct.pack('<iii', 1, 79, 4),
            zlib.compress(poses_raw) + struct.pack('<iii', 1, 79 * 12, 5),
        ))
    before = path.read_bytes()
    result = seed_working_memory(path, [0] * 6)
    assert not result['seeded'] and result['missing_optimized_nodes'] == 1
    assert path.read_bytes() == before


def test_restart_and_full_rollback_retain_complete_global_reference(tmp_path, monkeypatch):
    source, private = tmp_path / 'source.db', tmp_path / 'localization.db'
    fixture_db(source)
    # Real map1 has one-way constraints; full-mode rollback must restore them,
    # not leave retrieval-only reverse edges in the original graph topology.
    with sqlite3.connect(source) as db:
        db.execute('DELETE FROM Link WHERE from_id=1 AND to_id=2')
    shutil.copyfile(source, private)
    before = source.read_bytes()
    argv = ['prepare', '--source', str(source), '--database', str(private),
            '--pose', '0 0 0 0 0 0', '--report', str(tmp_path / 'report.json')]
    monkeypatch.setattr(sys, 'argv', argv)
    main()
    reference = private.with_suffix('.global_graph.json').read_bytes()
    # A normal native shutdown can leave a different optimized local subset.
    with sqlite3.connect(private) as db:
        db.execute('UPDATE Admin SET opt_ids=NULL,opt_poses=NULL')
    main()
    assert private.with_suffix('.global_graph.json').read_bytes() == reference
    with sqlite3.connect(private) as db:
        assert len(optimized_positions(*db.execute(
            'SELECT opt_ids,opt_poses FROM Admin').fetchone())) == 40
    monkeypatch.setattr(sys, 'argv', argv + ['--mode', 'full'])
    main()
    with sqlite3.connect(private) as db:
        assert len(optimized_positions(*db.execute(
            'SELECT opt_ids,opt_poses FROM Admin').fetchone())) == 80
        assert db.execute('SELECT count(*) FROM Link WHERE type=7').fetchone()[0] == 0
        assert db.execute(
            'SELECT count(*) FROM Link WHERE from_id=1 AND to_id=2').fetchone()[0] == 0
        assert db.execute(
            'SELECT count(*) FROM Link WHERE from_id=2 AND to_id=1').fetchone()[0] == 1
        assert not db.execute(
            "SELECT 1 FROM sqlite_master WHERE name='NavigationMemoryReverse'").fetchone()
    assert source.read_bytes() == before


def test_cli_refuses_source_database(tmp_path, monkeypatch):
    source = tmp_path / 'source.db'
    fixture_db(source)
    before = source.read_bytes()
    monkeypatch.setattr(sys, 'argv', [
        'prepare', '--source', str(source), '--database', str(source),
        '--pose', '0 0 0 0 0 0', '--report', str(tmp_path / 'report.json')])
    with pytest.raises(ValueError, match='source map'):
        main()
    assert source.read_bytes() == before


def test_full_mode_preserves_native_checkpoint_despite_stale_sidecar(tmp_path, monkeypatch):
    source, private = tmp_path / 'source.db', tmp_path / 'localization.db'
    fixture_db(source)
    shutil.copyfile(source, private)
    # A completed native session owns the latest graph/index. A sidecar left
    # from an old experiment must not rewind it or invalidate the saved index.
    private.with_suffix('.global_graph.json').write_text('{"obsolete": true}')
    before = private.read_bytes()
    monkeypatch.setattr(sys, 'argv', [
        'prepare', '--source', str(source), '--database', str(private),
        '--pose', '', '--mode', 'full', '--report', str(tmp_path / 'report.json')])
    main()
    assert private.read_bytes() == before


def test_forward_retrieval_links_restored_with_inverse_geometry(tmp_path):
    path = tmp_path / 'map.db'
    fixture_db(path)
    with sqlite3.connect(path) as db:
        db.execute('DELETE FROM Link WHERE from_id=1 AND to_id=2')
        t = struct.pack('<12f', 0, -1, 0, 2, 1, 0, 0, 3, 0, 0, 1, 4)
        db.execute('UPDATE Link SET transform=? WHERE from_id=2 AND to_id=1', (t,))
        assert restore_reverse_links(db) == 1
        inverse = db.execute(
            'SELECT transform FROM Link WHERE from_id=1 AND to_id=2').fetchone()[0]
        assert struct.unpack('<12f', inverse) == (0, 1, 0, -3, -1, 0, 0, 2, 0, 0, 1, -4)
        original = db.execute('SELECT transform FROM Link WHERE from_id=2 AND to_id=1').fetchone()
        assert original[0] == t
        assert restore_reverse_links(db) == 0


def test_rehearsal_redirect_is_not_reversed_and_old_adapter_reverse_is_removed(tmp_path):
    path = tmp_path / 'map.db'
    fixture_db(path)
    with sqlite3.connect(path) as db:
        db.execute('DELETE FROM Link WHERE from_id=1 AND to_id=2')
        db.execute('UPDATE Link SET transform=? WHERE from_id=2 AND to_id=1', (bytes(48),))
        db.execute('UPDATE Node SET weight=-9 WHERE id=2')
        assert restore_reverse_links(db) == 0
        assert db.execute('SELECT 1 FROM Link WHERE from_id=1 AND to_id=2').fetchone() is None
        # Upgrade a private DB made by the old adapter, without changing the
        # original outgoing redirect or its payload.
        original = db.execute('SELECT * FROM Link WHERE from_id=2 AND to_id=1').fetchone()
        db.execute('INSERT INTO Link SELECT 1,2,type,transform,information_matrix,user_data '
                   'FROM Link WHERE from_id=2 AND to_id=1')
        db.execute('INSERT INTO NavigationMemoryReverse VALUES(1,2,0)')
        assert restore_reverse_links(db) == 0
        assert db.execute('SELECT 1 FROM Link WHERE from_id=1 AND to_id=2').fetchone() is None
        assert db.execute('SELECT * FROM Link WHERE from_id=2 AND to_id=1').fetchone() == original
        assert db.execute(
            'SELECT 1 FROM NavigationMemoryReverse WHERE from_id=1 AND to_id=2').fetchone() is None


def test_absolute_sensor_priors_are_not_silently_enabled_or_overwritten(tmp_path):
    path = tmp_path / 'private.db'
    fixture_db(path)
    with sqlite3.connect(path) as db:
        db.execute('INSERT INTO Link SELECT 1,1,7,transform,information_matrix,NULL '
                   'FROM Link LIMIT 1')
    before = path.read_bytes()
    with pytest.raises(ValueError, match='absolute sensor priors'):
        seed_working_memory(path, [0] * 6)
    assert path.read_bytes() == before


def test_global_start_without_hint_covers_distant_regions_and_preserves_geometry(tmp_path):
    path = tmp_path / 'private.db'
    fixture_db(path)
    before = payload(path)
    with sqlite3.connect(path) as db:
        graph = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
    result = seed_working_memory(path, [], max_nodes=30, graph=graph, global_selection=True)
    assert result['seeded'] and result['nodes'] == 30 and result['selection'] == 'global'
    assert payload(path) == before
    with sqlite3.connect(path) as db:
        positions = optimized_positions(
            *db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        )
        assert any(x < 5 for x, y, z in positions.values())
        assert any(x > 140 for x, y, z in positions.values())
        # Advancing the checkpoint must not rewrite unselected words.
        assert db.execute(
            "SELECT count(*) FROM Word WHERE time_enter='2026-10-22 10:00:00'").fetchone()[0] == 50
    seed_working_memory(path, [0] * 6, max_nodes=30, graph=graph, global_selection=True)
    with sqlite3.connect(path) as db:
        selected = db.execute('SELECT id FROM Node WHERE time_enter>= '
                              '(SELECT max(time_enter) FROM Info)').fetchall()
        assert len(selected) == 30
        assert any(n > 40 for n, in selected)  # A hint never restricts the whole search.


def test_departure_references_cover_motion_beyond_repeated_origin_frames():
    xs = [0.] * 60 + list(range(1, 601))
    ids = list(range(1, len(xs) + 1))
    poses = [v for x in xs for v in [1, 0, 0, x, 0, 1, 0, 0, 0, 0, 1, 0]]
    args = matrix(ids, 'i', 4), matrix(poses, 'f', 5), set(ids), 80, [0] * 6
    selected, coverage = global_nodes(*args, radius=15.)
    baseline, baseline_coverage = global_nodes(*args, radius=.01)

    def departure_gap(nodes):
        return max(min(abs(x - xs[n - 1]) for n in nodes) for x in range(16))
    assert len(set(selected)) == len(set(baseline)) == 80
    assert coverage <= baseline_coverage
    assert departure_gap(selected) < departure_gap(baseline)
    assert set(ids[:8]).issubset(selected)


def test_global_mode_refuses_unbounded_fallback(tmp_path, monkeypatch):
    source, private = tmp_path/'source.db', tmp_path/'private.db'
    fixture_db(source)
    shutil.copyfile(source, private)
    with sqlite3.connect(private) as db:
        db.execute('DELETE FROM Word')
    monkeypatch.setattr(
        sys,
        'argv',
        [
            'prepare',
            '--source',
            str(source),
            '--database',
            str(private),
            '--pose',
            '',
            '--mode',
            'global',
            '--report',
            str(tmp_path / 'report.json'),
        ],
    )
    with pytest.raises(ValueError, match='Bounded global initialization refused'):
        main()
    import json
    failed = json.loads((tmp_path/'startup_failure.json').read_text())
    assert failed['status'] == 'failed' and failed['stage'] == 'localization_memory'
    assert 'dictionary incomplete' in failed['reason']


def test_last_location_priority_keeps_origin_and_distant_search_available(tmp_path):
    path = tmp_path / 'private.db'
    fixture_db(path)
    before = payload(path)
    with sqlite3.connect(path) as db:
        graph = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
    report = seed_working_memory(
        path, [174., 0., 0., 0., 0., 0.], max_nodes=30,
        graph=graph, global_selection=True)
    with sqlite3.connect(path) as db:
        selected = optimized_positions(
            *db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        )
    assert report['nodes'] == len(selected) == 30
    assert set(range(71, 78)) <= selected.keys()  # Seven nearest to the remembered pose.
    assert {1, 2, 3} <= selected.keys()  # Rover may have been returned to the origin.
    assert any(41 <= node <= 60 for node in selected)  # Search still covers the other region.
    assert payload(path) == before


def binary_feature_database(path):
    fixture_db(path)
    with sqlite3.connect(path) as db:
        db.execute('ALTER TABLE Word ADD COLUMN descriptor_size INTEGER')
        db.execute('ALTER TABLE Feature ADD COLUMN descriptor_size INTEGER')
        db.execute('UPDATE Word SET descriptor=zeroblob(32),descriptor_size=32')
        db.execute('UPDATE Feature SET descriptor=zeroblob(32),descriptor_size=32')


def test_restart_repairs_only_exact_missing_selected_dictionary_entry(tmp_path):
    path = tmp_path/'private.db'
    binary_feature_database(path)
    before = payload(path)
    with sqlite3.connect(path) as db:
        graph = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        db.execute('DELETE FROM Word WHERE id IN (3,80)')
    result = seed_working_memory(path, [0]*6, graph=graph)
    assert result['seeded'] and result['dictionary_words_restored'] == 1
    after = payload(path)
    assert after[0] == before[0] and after[2:] == before[2:]
    assert after[1] == [row for row in before[1] if row[0] != 80]
    # Reopening the seeded DB is idempotent and does not repair distant words.
    result = seed_working_memory(path, [0]*6, graph=graph)
    assert result['seeded'] and result['dictionary_words_restored'] == 0


@pytest.mark.parametrize('damage', [
    'UPDATE Feature SET descriptor=NULL WHERE word_id=3',
    'UPDATE Feature SET descriptor_size=31 WHERE word_id=3',
    'INSERT INTO Feature SELECT 4,3,randomblob(32),32',
])
def test_dictionary_repair_refuses_missing_or_ambiguous_descriptors_atomically(tmp_path, damage):
    path = tmp_path/'private.db'
    binary_feature_database(path)
    with sqlite3.connect(path) as db:
        db.execute('DELETE FROM Word WHERE id=3')
        db.execute(damage)
    before = path.read_bytes()
    result = seed_working_memory(path, [0]*6)
    assert not result['seeded'] and 'dictionary incomplete' in result['reason']
    assert path.read_bytes() == before


def test_global_cache_rebuild_restores_source_associations_without_changing_source(
    tmp_path, monkeypatch
):
    source, private = tmp_path/'source.db', tmp_path/'private.db'
    binary_feature_database(source)
    shutil.copyfile(source, private)
    source_before = source.read_bytes()
    with sqlite3.connect(private) as db:
        db.execute('DELETE FROM Word WHERE id=3')
        db.execute('INSERT INTO Feature SELECT 4,3,randomblob(32),32')
    report = tmp_path/'memory.json'
    monkeypatch.setattr(
        sys,
        'argv',
        [
            'prepare',
            '--source',
            str(source),
            '--database',
            str(private),
            '--pose',
            '0 0 0 0 0 0',
            '--mode',
            'global',
            '--nodes',
            '30',
            '--report',
            str(report),
            '--rebuild-cache',
        ],
    )
    main()
    import json
    result = json.loads(report.read_text())
    assert result['seeded'] and result['nodes'] == 30 and result['cache_rebuilt_from_source']
    assert source.read_bytes() == source_before
    assert payload(private) == payload(source)
    assert not list(tmp_path.glob('private.db.rebuild-*'))


def test_unrepairable_source_keeps_old_private_cache_and_fails_closed(tmp_path, monkeypatch):
    source, private = tmp_path/'source.db', tmp_path/'private.db'
    binary_feature_database(source)
    with sqlite3.connect(source) as db:
        db.execute('DELETE FROM Word')
        db.execute('UPDATE Feature SET descriptor=NULL')
    shutil.copyfile(source, private)
    original = private.read_bytes()
    monkeypatch.setattr(
        sys,
        'argv',
        [
            'prepare',
            '--source',
            str(source),
            '--database',
            str(private),
            '--pose',
            '',
            '--mode',
            'global',
            '--report',
            str(tmp_path / 'memory.json'),
            '--rebuild-cache',
        ],
    )
    with pytest.raises(ValueError, match='Source cache rebuild refused'):
        main()
    assert private.read_bytes() == original and source.read_bytes() == original
    assert not list(tmp_path.glob('private.db.rebuild-*'))


@pytest.mark.parametrize('existing_reference', [False, True])
def test_cache_install_failure_preserves_database_and_graph(
    tmp_path, monkeypatch, existing_reference
):
    from rover_navigation import localization_memory as memory
    source, private = tmp_path/'source.db', tmp_path/'private.db'
    binary_feature_database(source)
    shutil.copyfile(source, private)
    original = private.read_bytes()
    reference = private.with_suffix('.global_graph.json')
    if existing_reference:
        reference.write_bytes(b'previous graph reference')
    replace = memory.os.replace

    def fail_database_install(src, dst):
        if dst == private:
            raise OSError('simulated database install failure')
        return replace(src, dst)

    monkeypatch.setattr(memory.os, 'replace', fail_database_install)
    with pytest.raises(OSError, match='simulated database install failure'):
        rebuild_global_cache(private, source, [0]*6, 15., 30)
    assert private.read_bytes() == original and source.read_bytes() == original
    assert reference.exists() == existing_reference
    if existing_reference:
        assert reference.read_bytes() == b'previous graph reference'
    assert not list(tmp_path.glob('*.partial'))
    assert not list(tmp_path.glob('private.db.rebuild-*'))


@pytest.mark.parametrize('target', ['source', 'private'])
@pytest.mark.parametrize('suffix', ['-wal', '-shm', '-journal'])
def test_cache_rebuild_refuses_sqlite_journal_files(tmp_path, target, suffix):
    source, private = tmp_path/'source.db', tmp_path/'private.db'
    binary_feature_database(source)
    shutil.copyfile(source, private)
    original = private.read_bytes()
    journal = tmp_path/(target+'.db'+suffix)
    journal.write_bytes(b'outstanding SQLite state')
    with pytest.raises(ValueError, match='closed SQLite database'):
        rebuild_global_cache(private, source, [0]*6, 15., 30)
    assert private.read_bytes() == original and source.read_bytes() == original
    assert journal.read_bytes() == b'outstanding SQLite state'
    assert not list(tmp_path.glob('private.db.rebuild-*'))
