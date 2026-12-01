#!/usr/bin/env bash
set -euo pipefail
source "$HOME/.config/campus-rover/mission.env"
deploy_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
campus_public_url="$(python3 "$deploy_dir/../campus_mission/tunnel_status.py" --port "${CAMPUS_WEB_PORT:-8080}")"
if [[ -n "$campus_public_url" ]]; then
  printf 'External control link: %s/#access=%s\n' "$campus_public_url" "$CAMPUS_WEB_TOKEN"
fi
printf 'Local control link: http://%s.local:%s/#access=%s\n' "$(hostname)" "${CAMPUS_WEB_PORT:-8080}" "$CAMPUS_WEB_TOKEN"
campus_lan_ip="$(python3 - <<'PY'
import json
import subprocess
try:
    routes = json.loads(subprocess.check_output(
        ['ip', '-j', '-4', 'route', 'get', '1.1.1.1'], stderr=subprocess.DEVNULL))
    print(routes[0].get('prefsrc', ''))
except (OSError, subprocess.CalledProcessError, ValueError, IndexError):
    pass
PY
)"
if [[ -n "$campus_lan_ip" ]]; then
  printf 'Same-network IP link (DNS not required): http://%s:%s/#access=%s\n' "$campus_lan_ip" "${CAMPUS_WEB_PORT:-8080}" "$CAMPUS_WEB_TOKEN"
fi
