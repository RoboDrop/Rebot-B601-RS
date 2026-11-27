#!/bin/sh
# Start Motion Studio and establish telemetry; never enable torque or move.
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)"
./start-motion-studio.command
exec .venv/bin/python - <<'PY'
import json
import urllib.error
import urllib.request

request = urllib.request.Request('http://127.0.0.1:8776/api/connect',
    data=b'{}', headers={'Content-Type': 'application/json'})
try:
    state = json.load(urllib.request.urlopen(request, timeout=15))
except urllib.error.HTTPError as exc:
    raise SystemExit(json.load(exc).get('error', str(exc)))
print('Rebot connected. Telemetry is running; motors have not been enabled.')
if state.get('pose_warning'):
    print('Connected, but motion is blocked:', state['pose_warning'])
PY
