import pytest


@pytest.fixture(autouse=True)
def isolated_offline_lock(tmp_path, monkeypatch):
    # Tests exercise a real lock in their own workspace, never the live rover's
    # offline discovery session. Individual interlock tests still acquire it.
    monkeypatch.setattr('campus_mission.offline_lock.lock_path', lambda: tmp_path/'discovery.lock')
