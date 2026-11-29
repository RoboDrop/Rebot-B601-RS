#!/bin/sh
# Support the arm before running: disabling torque can let it fall.
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)"
exec .venv/bin/python - <<'PY'
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import urllib.error
import urllib.request

listeners = subprocess.run(['lsof', '-t', '-iTCP:8776', '-sTCP:LISTEN'],
    capture_output=True, text=True).stdout.split()
if not listeners:
    raise SystemExit('Motion Studio is not running. Motor torque state is unknown; support the arm before power-off.')
pid_file = Path('.runtime/server.pid')
if not pid_file.exists() or listeners != [pid_file.read_text().strip()]:
    raise SystemExit('Port 8776 does not match this launcher’s server. Use Stop / Disconnect in the app; no process was stopped.')
pid = int(listeners[0])
command = subprocess.check_output(['ps', '-p', str(pid), '-o', 'command='], text=True)
if '-m rebot_planner.server' not in command:
    raise SystemExit('Unexpected process; no process was stopped.')
print('Stopping motors and releasing the CAN adapter...', flush=True)
request = urllib.request.Request('http://127.0.0.1:8776/api/disconnect',
    data=b'{}', headers={'Content-Type': 'application/json'})
try:
    state = json.load(urllib.request.urlopen(request, timeout=15))
except urllib.error.HTTPError as exc:
    raise SystemExit(json.load(exc).get('error', str(exc)))
deadline = time.monotonic() + 120
while state['phase'] != 'disconnected' and time.monotonic() < deadline:
    time.sleep(0.5)
    with urllib.request.urlopen('http://127.0.0.1:8776/api/status', timeout=5) as response:
        state = json.load(response)
if state['phase'] != 'disconnected' or state.get('error', '').startswith('Disable failed:'):
    raise SystemExit('Could not confirm shutdown: ' + state.get('error', state['phase']))
os.kill(pid, signal.SIGTERM)
for _ in range(100):
    result = subprocess.run(['ps', '-p', str(pid), '-o', 'stat='], capture_output=True, text=True)
    if result.returncode or result.stdout.strip().startswith('Z'):
        print('Motion Studio stopped. With the arm supported, switch off robot power.')
        break
    time.sleep(0.1)
else:
    raise SystemExit('Adapter released, but server has not exited. Check before restarting.')
PY
