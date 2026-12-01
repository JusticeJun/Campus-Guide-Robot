"""
Prepare RTAB's startup working set in a locked, private localization DB.

Nodes, links, images and descriptors stay in the DB for native retrieval.
The full optimized pose checkpoint is retained in a small sidecar; the DB's
startup pose checkpoint contains the selected nodes in the SAME map coordinates.
This adapter is specific to RTAB-Map's 0.23 SQLite checkpoint format.
"""

import argparse
import base64
from contextlib import closing
import json
import math
import os
from pathlib import Path
import sqlite3
import struct
import subprocess
import tempfile
import time
import zlib

import numpy as np

from rover_navigation.localization_database import source_identity


def restore_selected_words(db):
    """
    Restore missing binary vocabulary entries from intact local features.

    Native localization can remap a retrieved feature's word id, then exit
    without saving its temporary dictionary. Reuse only an unambiguous exact
    descriptor for that SAME id. Never synthesize a descriptor, rewrite a
    feature, or change an existing dictionary entry. The caller's transaction
    and private-DB writer lease cover this repair and the checkpoint together.
    """
    missing = {row[0] for row in db.execute(
        'SELECT id FROM selected_words WHERE NOT EXISTS '
        '(SELECT 1 FROM Word WHERE Word.id=selected_words.id)')}
    if not missing:
        return 0
    # Older databases without raw descriptors cannot be repaired this way.
    for table in ('Word', 'Feature'):
        columns = {row[1] for row in db.execute('PRAGMA table_info(' + table + ')')}
        if not {'descriptor', 'descriptor_size'} <= columns:
            return None
    candidates = {}
    for word, size, descriptor in db.execute(
        'SELECT word_id,descriptor_size,descriptor FROM Feature '
        'WHERE node_id IN (SELECT id FROM selected_nodes) '
        'AND word_id IN (SELECT id FROM selected_words WHERE NOT EXISTS '
            '(SELECT 1 FROM Word WHERE Word.id=selected_words.id))'):
        # This runtime uses binary BRIEF/ORB words. A different or incomplete
        # format must use its native repair path, not an inferred conversion.
        if size not in (32, 64) or descriptor is None or len(descriptor) != size:
            return None
        candidate = (size, bytes(descriptor))
        if word in candidates and candidates[word] != candidate:
            return None
        candidates[word] = candidate
    if set(candidates) != missing:
        return None
    checkpoint = db.execute('SELECT max(time_enter) FROM Info').fetchone()[0]
    db.executemany('INSERT INTO Word(id,descriptor_size,descriptor,time_enter) VALUES(?,?,?,?)',
                   ((word, *candidates[word], checkpoint) for word in sorted(missing)))
    return len(missing)


def write_report(path, value):
    temporary = Path(str(path) + '.partial')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    os.replace(temporary, path)


def remove_reference_priors(db):
    """Remove only constraints created by this adapter, never mapping priors."""
    if db.execute("SELECT 1 FROM sqlite_master WHERE name='NavigationMemoryPrior'").fetchone():
        db.execute('DELETE FROM Link WHERE from_id=to_id AND type=7 '
                   'AND from_id IN (SELECT id FROM NavigationMemoryPrior)')
        db.execute('DROP TABLE NavigationMemoryPrior')


def remove_reverse_links(db):
    """Undo only links added for partial-memory retrieval before full loading."""
    if db.execute("SELECT 1 FROM sqlite_master WHERE name='NavigationMemoryReverse'").fetchone():
        db.execute('DELETE FROM Link WHERE EXISTS '
                   '(SELECT 1 FROM NavigationMemoryReverse r WHERE '
                   'r.from_id=Link.from_id AND r.to_id=Link.to_id AND r.type=Link.type)')
        db.execute('DROP TABLE NavigationMemoryReverse')


def install_reference_priors(db, ids_blob, poses_blob):
    """
    Keep the saved static map fixed when native retrieval optimizes a subset.

    These are map reference constraints, not fresh localization measurements.
    Use native RGBD/LocalizationPriorError's default 1 mm / 0.001 rad error.
    Existing absolute sensor priors must not become enabled as a side effect.
    """
    remove_reference_priors(db)
    if db.execute('SELECT 1 FROM Link WHERE type=7 LIMIT 1').fetchone():
        raise ValueError('map contains absolute sensor priors; use localization_memory:=full')
    ids_raw, poses_raw = zlib.decompress(ids_blob), zlib.decompress(poses_blob)
    ids = struct.unpack('<' + 'i' * (len(ids_raw) // 4), ids_raw)
    valid = {row[0] for row in db.execute('SELECT id FROM Node')}
    information = struct.pack('<36d', *[1e6 if i % 7 == 0 else 0.0 for i in range(36)])
    rows = [(node, node, poses_raw[i * 48:(i + 1) * 48], information)
            for i, node in enumerate(ids) if node > 0 and node in valid]
    db.execute('CREATE TABLE NavigationMemoryPrior(id INTEGER PRIMARY KEY)')
    db.executemany('INSERT INTO NavigationMemoryPrior VALUES(?)', ((row[0],) for row in rows))
    db.executemany('INSERT INTO Link(from_id,to_id,type,transform,information_matrix,user_data) '
                   'VALUES(?,?,7,?,?,NULL)', rows)
    return len(rows)


def restore_reverse_links(db):
    """
    Complete equivalent reverse constraints, following native Link::inverse().

    RTAB's per-node SQL loader reads only outgoing edges. A DB with one
    direction only cannot prefetch the forward trajectory.
    No new geometric measurement is invented; existing directions are untouched.
    """
    # Older adapters reversed rehearsal redirects (null transforms to a merged
    # node). This makes native retrieval resurrect weight=-9 signatures with no
    # metric path, and optimizeCurrentMap may drop the current signature. Undo
    # only OUR reverse redirects, retaining the original native redirect.
    db.execute('CREATE TABLE IF NOT EXISTS NavigationMemoryReverse('
               'from_id INTEGER,to_id INTEGER,type INTEGER,PRIMARY KEY(from_id,to_id,type))')
    db.execute('DELETE FROM Link WHERE transform=zeroblob(48) AND EXISTS '
               '(SELECT 1 FROM NavigationMemoryReverse r WHERE '
               'r.from_id=Link.from_id AND r.to_id=Link.to_id AND r.type=Link.type)')
    db.execute(
        'DELETE FROM NavigationMemoryReverse WHERE NOT EXISTS '
        '(SELECT 1 FROM Link l WHERE l.from_id=NavigationMemoryReverse.from_id '
        'AND l.to_id=NavigationMemoryReverse.to_id AND l.type=NavigationMemoryReverse.type)'
    )
    missing = db.execute(
        'SELECT a.from_id,a.to_id,a.type,a.transform,a.information_matrix FROM Link a '
        'JOIN Node n1 ON n1.id=a.from_id JOIN Node n2 ON n2.id=a.to_id '
        'WHERE a.from_id>0 AND a.to_id>0 AND a.from_id!=a.to_id AND a.type BETWEEN 0 AND 6 '
        'AND n1.weight>=0 AND n2.weight>=0 AND a.transform!=zeroblob(48) '
        'AND NOT EXISTS (SELECT 1 FROM Link b WHERE b.from_id=a.to_id '
        'AND b.to_id=a.from_id AND b.type=a.type)'
    ).fetchall()
    for from_id, to_id, kind, transform, information in missing:
        if not transform or len(transform) != 48 or not information or len(information) != 288:
            raise ValueError('unsupported link format; cannot restore reverse constraints')
        values = struct.unpack('<12f', transform)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('invalid transform in map link')
        db.execute('INSERT INTO NavigationMemoryReverse VALUES(?,?,?)', (to_id, from_id, kind))
        rotation = [[values[i * 4 + j] for j in range(3)] for i in range(3)]
        translation = [values[i * 4 + 3] for i in range(3)]
        for i in range(3):
            for j in range(3):
                dot = sum(rotation[k][i] * rotation[k][j] for k in range(3))
                if abs(dot - int(i == j)) > 0.001:
                    raise ValueError('nonrigid transform in map link')
        inverse = []
        for i in range(3):
            inverse.extend(rotation[j][i] for j in range(3))
            inverse.append(-sum(rotation[j][i] * translation[j] for j in range(3)))
        # Native Link::inverse keeps the information matrix and drops user_data.
        db.execute('INSERT INTO Link(from_id,to_id,type,transform,information_matrix,user_data) '
                   'VALUES(?,?,?,?,?,NULL)',
                   (to_id, from_id, kind, struct.pack('<12f', *inverse), information))
    return len(missing)


def optimized_positions(ids_blob, poses_blob):
    """Decode OpenCV matrices stored by RTAB, never session-local Node.pose."""
    def unpack(blob, cv_type, scalar):
        if not blob or len(blob) < 13:
            raise ValueError('optimized map poses are not saved')
        rows, cols, kind = struct.unpack('<iii', blob[-12:])
        if rows != 1 or kind != cv_type or not 0 < cols <= 12000000:
            raise ValueError('unsupported optimized pose matrix')
        raw = zlib.decompress(blob[:-12])
        if len(raw) != cols * 4:
            raise ValueError('invalid optimized pose matrix size')
        return struct.unpack('<' + scalar * cols, raw)

    ids = unpack(ids_blob, 4, 'i')
    poses = unpack(poses_blob, 5, 'f')
    if len(poses) != 12 * len(ids) or len(set(ids)) != len(ids):
        raise ValueError('inconsistent optimized pose IDs')
    if not all(math.isfinite(v) for v in poses):
        raise ValueError('nonfinite optimized map pose')
    return {node: (poses[i * 12 + 3], poses[i * 12 + 7], poses[i * 12 + 11])
            for i, node in enumerate(ids) if node > 0}


def global_nodes(ids_blob, poses_blob, valid_ids, max_nodes, pose=None, radius=15.0):
    """
    Farthest-point cover of the entire map, including viewing direction.

    Selection changes retrieval membership only, never the saved map geometry.
    A hint reserves at most one quarter of the budget. A further tenth retains
    the usual origin departure when the rover has been moved back there. The
    rest covers the map. Distances use metres with a 3 m heading scale.
    """
    ids = np.frombuffer(zlib.decompress(ids_blob), dtype='<i4')
    transforms = np.frombuffer(zlib.decompress(poses_blob), dtype='<f4').reshape(-1, 12)
    keep = np.array([int(n) in valid_ids for n in ids])
    ids, transforms = ids[keep], transforms[keep]
    yaw = np.arctan2(transforms[:, 4], transforms[:, 0])
    features = np.column_stack((transforms[:, 3], transforms[:, 7],
                                3 * np.cos(yaw), 3 * np.sin(yaw)))
    if not len(ids):
        raise ValueError('no globally anchored nodes')
    selected, distance = [], np.full(len(ids), np.inf)

    def add(index):
        if distance[index] < 0:
            return
        selected.append(int(index))
        np.minimum(distance, np.sum((features - features[index]) ** 2, axis=1), out=distance)
        distance[selected] = -1

    if pose:
        near = np.sum((features[:, :2] - np.array(pose[:2])) ** 2, axis=1)
        for i in np.argsort(near, kind='stable')[:min(max_nodes // 4, len(ids))]:
            add(i)
        origin_distance = np.sum(features[:, :2] ** 2, axis=1)
        for i in np.argsort(origin_distance, kind='stable')[:min(max_nodes // 10, len(ids))]:
            add(i)
    else:
        add(int(np.argmin(np.sum(features[:, :2] ** 2, axis=1))))
    while len(selected) < min(max_nodes, len(ids)):
        add(int(np.argmax(distance)))
    if pose and max_nodes >= 40:
        # Repeated mapping passes can put the entire local quota within a
        # few centimetres of the hint. Retain the closest anchors and all
        # global samples, then cover distinct departure views with the rest.
        hint_order = np.argsort(near, kind='stable')[:max_nodes // 4]
        retained = set(hint_order[:len(hint_order) // 2])
        retained.update(np.argsort(origin_distance, kind='stable')[:max_nodes // 10])
        movable = set(hint_order) - retained
        if movable:
            original_coverage = distance.max()
            previous = selected.copy()
            selected.clear()
            distance.fill(np.inf)
            for i in previous:
                if i not in movable:
                    add(i)
            local = np.flatnonzero(near <= radius * radius)
            while len(selected) < len(previous) and len(local):
                i = local[np.argmax(distance[local])]
                if distance[i] <= 0:
                    break
                add(i)
            for i in previous:
                if len(selected) == len(previous):
                    break
                add(i)
            # A hint must never reduce the measured whole-map coverage.
            if distance.max() > original_coverage:
                return [int(ids[i]) for i in previous], math.sqrt(
                    max(0., float(original_coverage)))
    return [int(ids[i]) for i in selected], math.sqrt(max(0., float(distance.max())))


def seed_working_memory(database, pose, radius=15.0, max_nodes=400, graph=None,
                        global_selection=False):
    """
    Return a report; missing optimized map falls back to full initialization.

    The caller MUST hold LocalizationDatabase's writer lease and ensure no RTAB
    process has opened this DB. Failure rolls back the transaction; it never marks
    an incomplete seed as usable. Do not call on a mapping/source database.
    """
    pose = [float(v) for v in pose]
    if (len(pose) != 6 and not (global_selection and not pose)) or not all(
        math.isfinite(v) for v in pose
    ):
        raise ValueError('expected finite startup x y z roll pitch yaw')
    if not math.isfinite(radius) or radius <= 0 or max_nodes < 30:
        raise ValueError('invalid local memory radius or node budget')
    with closing(sqlite3.connect(str(database), timeout=1.0)) as db:
        with db:
            db.execute('BEGIN IMMEDIATE')
            admin = db.execute('SELECT version,opt_ids,opt_poses FROM Admin').fetchone()
            if not admin or not admin[0].startswith('0.23.'):
                raise ValueError('local memory requires RTAB SQLite 0.23.x')
            ids_blob, poses_blob = graph if graph else admin[1:]
            if not ids_blob or not poses_blob:
                return {'seeded': False, 'reason': 'no saved optimized map; load full map once'}
            positions = optimized_positions(ids_blob, poses_blob)
            valid_ids = {row[0] for row in db.execute('SELECT id FROM Node WHERE weight>=0')}
            missing = valid_ids.difference(positions)
            if missing:
                # A saved localization checkpoint may cover only one part of a
                # continued map. Retrieving an unanchored node can then change
                # the partial graph's coordinates. Never seed that checkpoint.
                return {'seeded': False, 'reason': 'optimized map checkpoint is incomplete',
                        'missing_optimized_nodes': len(missing), 'map_nodes': len(valid_ids)}
            ranked = sorted(
                (sum((v - p) ** 2 for v, p in zip(xyz, pose[:3])), node)
                for node, xyz in positions.items() if node in valid_ids
            )
            coverage = None
            if global_selection:
                selected, coverage = global_nodes(
                    ids_blob, poses_blob, valid_ids, max_nodes, pose, radius
                )
            else:
                selected = [node for distance,
                            node in ranked if distance <= radius ** 2][:max_nodes]
            if len(selected) < 30:
                return {'seeded': False, 'reason': 'too few mapped nodes near startup pose'}
            threshold = db.execute('SELECT max(time_enter) FROM Info').fetchone()[0]
            if not threshold:
                raise ValueError('missing RTAB session checkpoint')
            older = db.execute("SELECT datetime(?, '-1 second')", (threshold,)).fetchone()[0]
            if not older:
                raise ValueError('invalid RTAB checkpoint timestamp')
            db.execute('CREATE TEMP TABLE selected_nodes(id INTEGER PRIMARY KEY)')
            db.executemany('INSERT INTO selected_nodes VALUES (?)', ((n,) for n in selected))
            db.execute('CREATE TEMP TABLE selected_words(id INTEGER PRIMARY KEY)')
            db.execute('INSERT INTO selected_words SELECT DISTINCT word_id FROM Feature '
                       'WHERE node_id IN (SELECT id FROM selected_nodes) AND word_id>0')
            word_count = db.execute('SELECT count(*) FROM selected_words').fetchone()[0]
            restored_words = restore_selected_words(db) if word_count else None
            if restored_words is None:
                return {'seeded': False, 'reason': 'dictionary incomplete; full repair required'}
            reverse_links = restore_reverse_links(db)
            reference_priors = install_reference_priors(db, ids_blob, poses_blob)
            if global_selection:
                # Advance the session boundary instead of rewriting millions of
                # unselected Word rows on every start. Native retrieval still
                # finds every untouched descriptor by ID in long-term memory.
                previous = threshold
                threshold = db.execute(
                    "SELECT max(datetime('now'), datetime(?, '+1 second'))", (previous,)
                ).fetchone()[0]
                db.execute(
                    'UPDATE Info SET time_enter=? WHERE time_enter=?', (threshold, previous)
                )
            else:
                db.execute('UPDATE Node SET time_enter=? WHERE time_enter>=?', (older, threshold))
                db.execute('UPDATE Word SET time_enter=? WHERE time_enter>=?', (older, threshold))
            db.execute('UPDATE Node SET time_enter=? WHERE id IN '
                       '(SELECT id FROM selected_nodes)', (threshold,))
            db.execute('UPDATE Word SET time_enter=? WHERE id IN '
                       '(SELECT id FROM selected_words)', (threshold,))
            db.execute('UPDATE Info SET dictionary_size=? WHERE time_enter=?',
                       (word_count, threshold))
            # A serialized index for a different word set must never be restored.
            # Native 0.23 rejects optimized poses whose IDs are absent from WM.
            # Preserve the selected nodes' GLOBAL optimized transforms instead
            # of forcing a different partial-graph optimization at startup.
            # The caller retains the full checkpoint separately for restart/full mode.
            ids_raw, poses_raw = zlib.decompress(ids_blob), zlib.decompress(poses_blob)
            ids = struct.unpack('<' + 'i' * (len(ids_raw) // 4), ids_raw)
            selected_set = set(selected)
            indexes = [i for i, node in enumerate(ids) if node in selected_set]
            subset_ids = b''.join(ids_raw[i * 4:(i + 1) * 4] for i in indexes)
            subset_poses = b''.join(poses_raw[i * 48:(i + 1) * 48] for i in indexes)
            db.execute('UPDATE Admin SET dictionary_index=NULL,opt_ids=?,opt_poses=?', (
                zlib.compress(subset_ids) + struct.pack('<iii', 1, len(indexes), 4),
                zlib.compress(subset_poses) + struct.pack('<iii', 1, len(indexes) * 12, 5),
            ))
            farthest = max(d for d, node in ranked if node in selected_set)
            return {'seeded': True, 'nodes': len(selected), 'words': word_count,
                    'dictionary_words_restored': restored_words,
                    'map_nodes': len(valid_ids), 'radius_m': radius,
                    'farthest_m': math.sqrt(farthest), 'reverse_links_added': reverse_links,
                    'reference_priors': reference_priors,
                    **({'selection': 'global', 'coverage_pose_distance_m': coverage}
                       if global_selection else {})}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--database', required=True)
    parser.add_argument('--source', required=True)
    parser.add_argument('--pose', required=True)
    parser.add_argument('--report', required=True)
    parser.add_argument('--mode', choices=['auto', 'full', 'global'], default='auto')
    parser.add_argument('--radius', type=float, default=15.0)
    parser.add_argument('--nodes', type=int, default=400)
    parser.add_argument(
        '--rebuild-cache',
        action='store_true',
        help=(
            'Rebuild a private cache once from the preserved source if '
            'its dictionary cannot be restored'
        ),
    )
    args = parser.parse_args()
    try:
        prepare_memory(args)
    except Exception as exc:
        failure = {'status': 'failed', 'stage': 'localization_memory',
                   'reason': str(exc), 'time_ns': time.time_ns()}
        # The launch exit handler stops the runtime. Persist the cause BEFORE
        # shutdown so the web preparation can report it even when ROS exits 0.
        for path in (Path(args.report), Path(args.report).parent / 'startup_failure.json'):
            try:
                write_report(path, failure)
            except OSError:
                pass  # Preserve the original initialization error.
        raise


def rebuild_global_cache(database, source, pose, radius, nodes):
    """
    Replace only a validated private seed, before RTAB opens the working DB.

    Caller retains the launch writer lease. Ambiguous remapped feature words
    cannot be inferred from local descriptors; restore the source's original
    feature/word associations instead. A failed copy/seed leaves the cache intact.
    """
    if database.resolve() == source.resolve() or database.samefile(source):
        raise ValueError('cache rebuild must never modify the source map')

    def require_standalone(path):
        # A raw file copy/replacement cannot include another connection's WAL
        # or recover its rollback journal. Never delete those files to proceed.
        if any(Path(str(path)+suffix).exists() for suffix in ('-wal', '-shm', '-journal')):
            raise ValueError(
                'Cache rebuild requires a closed SQLite database without journal files: '
                + str(path)
            )

    require_standalone(source)
    require_standalone(database)
    identity = source_identity(source)
    with closing(sqlite3.connect(source.as_uri()+'?mode=ro', uri=True)) as db:
        graph = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
    if not graph or not all(graph):
        raise ValueError('Source map has no complete optimized graph for cache rebuild')
    optimized_positions(*graph)
    fd, name = tempfile.mkstemp(prefix=database.name+'.rebuild-', dir=database.parent)
    os.close(fd)
    pending = Path(name)
    try:
        subprocess.run(['cp', '--reflink=auto', '--', str(source), str(pending)], check=True)
        require_standalone(source)
        if source_identity(source) != identity or pending.stat().st_size != identity['size']:
            raise ValueError('Source map changed or cache copy is incomplete')
        report = seed_working_memory(pending, pose, radius, nodes, graph, global_selection=True)
        if not report['seeded']:
            raise ValueError('Source cache rebuild refused: '+json.dumps(report))
        require_standalone(source)
        require_standalone(pending)
        if source_identity(source) != identity:
            raise ValueError('Source map changed during cache rebuild')
        reference = {
            'source': identity,
            **{
                key: base64.b64encode(blob).decode('ascii')
                for key, blob in zip(('ids', 'poses'), graph)
            },
        }
        reference_path = database.with_suffix('.global_graph.json')
        previous_reference = reference_path.read_bytes() if reference_path.exists() else None
        write_report(reference_path, reference)
        try:
            require_standalone(database)
            os.replace(pending, database)
        except BaseException:
            # The reference is small and refers to the immutable source graph.
            # Restore its previous contents if installing the DB fails.
            if previous_reference is None:
                reference_path.unlink(missing_ok=True)
            else:
                rollback = Path(str(reference_path)+'.partial')
                rollback.write_bytes(previous_reference)
                os.replace(rollback, reference_path)
            raise
        return {**report, 'cache_rebuilt_from_source': True,
                'cache_rebuild_reason': 'ambiguous or missing cached dictionary entries'}
    finally:
        pending.unlink(missing_ok=True)


def prepare_memory(args):
    database, source = Path(args.database).resolve(), Path(args.source).resolve()
    if database == source or database.samefile(source):
        raise ValueError('memory preparation must never modify the source map')
    if args.mode == 'full':
        with closing(sqlite3.connect(database.as_uri() + '?mode=ro', uri=True)) as db:
            adapted = db.execute(
                "SELECT 1 FROM sqlite_master WHERE name IN "
                "('NavigationMemoryPrior', 'NavigationMemoryReverse') LIMIT 1"
            ).fetchone()
        if not adapted:
            # Native full localization may have saved a newer graph and index.
            # A sidecar from an old experiment must not overwrite that checkpoint.
            report = {'seeded': False, 'reason': 'native full checkpoint preserved'}
            Path(args.report).write_text(json.dumps(report, indent=2) + '\n')
            print('Localization memory: ' + json.dumps(report), flush=True)
            return
    identity = source_identity(source)
    reference = database.with_suffix('.global_graph.json')
    graph = None
    if reference.exists():
        data = json.loads(reference.read_text())
        if data['source'] == identity:
            graph = tuple(base64.b64decode(data[key], validate=True)
                          for key in ('ids', 'poses'))
            optimized_positions(*graph)
    if graph is None:
        with closing(sqlite3.connect(database.as_uri() + '?mode=ro', uri=True)) as db:
            graph = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        if graph and all(graph):
            optimized_positions(*graph)
            data = {'source': identity, **{
                key: base64.b64encode(blob).decode('ascii')
                for key, blob in zip(('ids', 'poses'), graph)}}
            temporary = reference.with_suffix('.partial')
            temporary.write_text(json.dumps(data))
            temporary.replace(reference)
        else:
            graph = None
    if args.mode == 'full' or (not args.pose and args.mode != 'global'):
        if graph:
            with closing(sqlite3.connect(database)) as db:
                with db:
                    remove_reference_priors(db)
                    remove_reverse_links(db)
                    db.execute('UPDATE Admin SET opt_ids=?,opt_poses=?', graph)
        report = {'seeded': False, 'reason': 'full-map initialization requested'}
    else:
        report = seed_working_memory(database, args.pose.split(), args.radius, args.nodes, graph,
                                     global_selection=args.mode == 'global')
        if (args.mode == 'global' and getattr(args, 'rebuild_cache', False)
                and report.get('reason') == 'dictionary incomplete; full repair required'):
            print(
                'Localization cache dictionary is inconsistent; '
                'rebuilding private cache from source',
                flush=True,
            )
            report = rebuild_global_cache(
                database, source, args.pose.split(), args.radius, args.nodes
            )
        if args.mode == 'global' and not report['seeded']:
            raise ValueError('Bounded global initialization refused: ' + json.dumps(report))
        if not report['seeded'] and graph:
            with closing(sqlite3.connect(database)) as db:
                with db:
                    remove_reference_priors(db)
                    remove_reverse_links(db)
                    db.execute('UPDATE Admin SET opt_ids=?,opt_poses=?', graph)
    Path(args.report).write_text(json.dumps(report, indent=2) + '\n')
    print('Localization memory: ' + json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
