#!/usr/bin/env python3
"""User-owned, pinned JetPack 6 Ollama installation; models stay outside Git."""
import hashlib
import json
from pathlib import Path
import subprocess
import urllib.request

VERSION = 'v0.40.13'
root = Path.home()/'.local/share/campus-rover/ollama'/VERSION
root.mkdir(parents=True, exist_ok=True)
release = json.load(urllib.request.urlopen(
    f'https://api.github.com/repos/ollama/ollama/releases/tags/{VERSION}', timeout=30))
for name in ('ollama-linux-arm64.tar.zst', 'ollama-linux-arm64-jetpack6.tar.zst'):
    asset = next(a for a in release['assets'] if a['name'] == name)
    digest = asset.get('digest', '')
    if not digest.startswith('sha256:'):
        raise RuntimeError('Official asset checksum missing: '+name)
    archive = root/name
    if not archive.exists():
        temporary = archive.with_suffix('.part')
        subprocess.run(['curl', '-fL', '--retry', '3', '-o', str(temporary),
                        asset['browser_download_url']], check=True)
        temporary.replace(archive)
    with archive.open('rb') as stream:
        actual = hashlib.file_digest(stream, 'sha256').hexdigest() if hasattr(hashlib, 'file_digest') else None
    if actual is None:
        checksum = hashlib.sha256()
        with archive.open('rb') as stream:
            for block in iter(lambda: stream.read(4*1024*1024), b''):
                checksum.update(block)
        actual = checksum.hexdigest()
    if actual != digest.split(':')[1]:
        raise RuntimeError('Checksum mismatch: '+name)
    subprocess.run(['tar', '--zstd', '-xf', str(archive), '-C', str(root)], check=True)
    archive.unlink()
link = root.parent/'current'
link.unlink(missing_ok=True)
link.symlink_to(root, target_is_directory=True)
unit = Path.home()/'.config/systemd/user/campus-ai.service'
unit.parent.mkdir(parents=True, exist_ok=True)
unit.write_text((Path(__file__).parent/'campus-ai.service').read_text())
subprocess.run(['systemctl', '--user', 'daemon-reload'], check=True)
subprocess.run(['systemctl', '--user', 'enable', '--now', 'campus-ai.service'], check=True)
print('Local Ollama installed. Pull configured models with OLLAMA_HOST=127.0.0.1:11435.')
