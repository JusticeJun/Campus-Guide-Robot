"""A partial map must never silently run with an old native matching core."""
import hashlib
import json
from launch import LaunchContext
import pytest

from rover_navigation.rtab_runtime import localization_map_environment


def installed_fixture(tmp_path, monkeypatch):
    import rover_navigation.rtab_runtime as runtime
    prefix = tmp_path / 'native'
    library = prefix / 'lib/librtabmap_core.so.0.23.13'
    library.parent.mkdir(parents=True)
    library.write_bytes(b'verified native build fixture')
    share = tmp_path / 'share'
    patch = share / 'native/rtabmap/fixed-map-poses.patch'
    patch.parent.mkdir(parents=True)
    patch.write_bytes(b'reviewed source correction fixture')
    manifest = {
        'schema': 1, 'version': '0.23.13',
        'source_commit': '25d2135b266761cfd2c0c1e772775a470802e4b0',
        'public_headers_sha256': 'current-distribution-headers',
        'library': 'lib/librtabmap_core.so.0.23.13',
        'library_sha256': hashlib.sha256(library.read_bytes()).hexdigest(),
        'patch_sha256': hashlib.sha256(patch.read_bytes()).hexdigest(),
    }
    report = prefix / 'nativefix.json'
    report.write_text(json.dumps(manifest))
    monkeypatch.setattr(runtime, 'get_package_share_directory', lambda _: str(share))
    monkeypatch.setattr(runtime, 'installed_core_headers_digest',
                        lambda: 'current-distribution-headers')
    return prefix, library, patch, report


def test_verified_core_environment_preserves_existing_dependencies(tmp_path, monkeypatch):
    prefix, library, _, _ = installed_fixture(tmp_path, monkeypatch)
    actions = localization_map_environment(prefix)
    context = LaunchContext()
    # LaunchContext exposes os.environ; restore the loader path for later ROS children.
    monkeypatch.setenv('LD_LIBRARY_PATH', '/opt/ros/humble/lib')
    for action in actions:
        action.execute(context)
    assert context.environment['LD_LIBRARY_PATH'] == (
        str(library.parent) + ':/opt/ros/humble/lib')


@pytest.mark.parametrize('changed', ['library', 'patch',
                         'version', 'commit', 'headers', 'manifest'])
def test_changed_build_cannot_authorize_partial_map(tmp_path, monkeypatch, changed):
    prefix, library, patch, report = installed_fixture(tmp_path, monkeypatch)
    if changed in ('library', 'patch'):
        (library if changed == 'library' else patch).write_bytes(b'outdated or modified')
    else:
        data = json.loads(report.read_text())
        if changed == 'version':
            data['version'] = '0.23.14'
        elif changed == 'commit':
            data['source_commit'] = 'unreviewed commit'
        elif changed == 'headers':
            data['public_headers_sha256'] = 'incompatible-distribution-update'
        else:
            data = []
        report.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='Rebuild with'):
        localization_map_environment(prefix)


def test_missing_core_is_a_preparation_error(tmp_path, monkeypatch):
    prefix, _, _, report = installed_fixture(tmp_path, monkeypatch)
    report.unlink()
    with pytest.raises(ValueError, match='before preparing localization'):
        localization_map_environment(prefix)
