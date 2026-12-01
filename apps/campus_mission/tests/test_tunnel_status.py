import asyncio
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import select
import subprocess
import sys

import httpx
import pytest

from campus_mission.app import create_app
from campus_mission.tunnel_status import active_tunnel_url, publish_tunnel
from test_mission import config, FakeAI, FakeBridge


DEPLOY = Path(__file__).resolve().parents[1]/'deploy'
URL = 'https://fixture-only.trycloudflare.com'
PORT = 8391


@pytest.fixture
def sandbox_home(tmp_path, monkeypatch):
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: tmp_path))
    return tmp_path


def test_legacy_unlocked_file_and_concurrent_readers(sandbox_home):
    assert active_tunnel_url() is None
    state = sandbox_home/'.local/state/campus-rover/public-url'
    state.parent.mkdir(parents=True)
    state.write_text(URL+'\n')
    with state.open('rb') as other_reader:
        fcntl.flock(other_reader, fcntl.LOCK_SH)
        assert active_tunnel_url() is None
    assert state.read_text() == URL+'\n'


def test_new_publisher_replaces_old_without_old_cleanup_invalidating_new(sandbox_home):
    second = 'https://second-fixture.trycloudflare.com'
    with ExitStack() as next_publisher:
        with publish_tunnel(URL, PORT):
            next_publisher.enter_context(publish_tunnel(second, PORT+1))
            assert active_tunnel_url(PORT) is None
            assert active_tunnel_url(PORT+1) == second
        assert active_tunnel_url(PORT+1) == second
    assert active_tunnel_url(PORT+1) is None


@pytest.mark.parametrize('abrupt', [False, True])
def test_launcher_lifetime_with_fake_cloudflared(sandbox_home, abrupt):
    # This substitute prints a hostname and waits for stdin. It makes no network calls.
    binary = sandbox_home/'.local/share/campus-tools/cloudflared/cloudflared'
    binary.parent.mkdir(parents=True)
    binary.write_text('#!/bin/sh\nprintf "quick tunnel | %s |\\n" "'+URL+'"\nread -r finish\n')
    binary.chmod(0o700)
    proc = subprocess.Popen([sys.executable, str(DEPLOY/'tunnel.py'), '--port', str(PORT)],
                            env={**os.environ,'HOME':str(sandbox_home)},
                            stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    try:
        readable,_,_ = select.select([proc.stdout],[],[],5)
        assert readable and URL in proc.stdout.readline()
        assert active_tunnel_url(PORT) == URL
        assert active_tunnel_url(PORT+1) is None
        if abrupt:
            proc.kill()
        else:
            proc.terminate()
        proc.wait(timeout=5)
        assert active_tunnel_url(PORT) is None
        if abrupt:
            state = sandbox_home/'.local/state/campus-rover/public-url'
            assert json.loads(state.read_bytes())['url'] == URL
    finally:
        proc.stdin.close()
        if proc.poll() is None:
            proc.kill()
        proc.wait(timeout=5)
        proc.stdout.close()


def test_state_api_and_show_access_agree_on_current_port(config, sandbox_home):
    cfg = sandbox_home/'.config/campus-rover/mission.env'
    cfg.parent.mkdir(parents=True)
    cfg.write_text('CAMPUS_WEB_TOKEN=synthetic-fixture-only\nCAMPUS_WEB_PORT='+str(PORT)+'\n')
    ip_stub = sandbox_home/'ip'
    ip_stub.write_text('#!/bin/sh\nexit 1\n')
    ip_stub.chmod(0o700)
    env = {**os.environ,'HOME':str(sandbox_home),'PATH':str(sandbox_home)+':'+os.environ['PATH']}
    app = create_app({**config,'port':PORT}, bridge=FakeBridge(), ai=FakeAI())

    async def exercise():
        transport = httpx.ASGITransport(app=app)
        async with app.router.lifespan_context(app), httpx.AsyncClient(
                transport=transport, base_url='http://fixture', headers={'Authorization':'Bearer '+config['token']}) as client:
            async def check(expected):
                state = await client.get('/api/state')
                assert state.json()['public_url'] == expected
                # Only fixture credentials enter this subprocess; its output is captured locally.
                lines = subprocess.check_output(['bash',str(DEPLOY/'show-access.sh')],env=env,text=True).splitlines()
                external = [line for line in lines if line.startswith('External control link: ')]
                assert bool(external) == bool(expected)
                if expected:
                    assert any(expected+'/#access=' in link for link in external)
                assert any(line.startswith('Local control link: ') for line in lines)

            await check(None)
            with publish_tunnel(URL,PORT+1):
                await check(None)
            with publish_tunnel(URL,PORT):
                await check(URL)
            await check(None)

    asyncio.run(exercise())
