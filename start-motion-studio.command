#!/bin/sh
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)"
if curl -fsS --max-time 1 http://127.0.0.1:8776/api/status >/dev/null 2>&1; then
  open http://127.0.0.1:8776
  exit 0
fi
# Never start a second server over a stuck one: it cannot bind the port, and it
# would overwrite server.pid, which the stop launcher needs.
if [ -n "$(lsof -t -iTCP:8776 -sTCP:LISTEN 2>/dev/null)" ]; then
  for attempt in 1 2 3 4 5; do
    if curl -fsS --max-time 2 http://127.0.0.1:8776/api/status >/dev/null 2>&1; then
      open http://127.0.0.1:8776
      exit 0
    fi
    sleep 1
  done
  printf '%s\n' 'Motion Studio is running but not answering. Support the arm, switch off robot power, then run ./stop-rebot.command.'
  exit 1
fi
if [ ! -f config/hardware.local.json ]; then
  printf '%s\n' 'Configure config/hardware.local.json first. See README.md.'
  exit 1
fi
mkdir -p .runtime
.venv/bin/python - <<'PY'
from pathlib import Path
import subprocess

with Path('.runtime/server.log').open('ab') as log:
    server = subprocess.Popen(
        ['./start.sh', '--hardware', 'config/hardware.local.json', '--allow-physical-execution'],
        stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
    )
Path('.runtime/server.pid').write_text(str(server.pid) + '\n')
PY
# The server is local; this loop never changes or restarts network services.
for attempt in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do
  if curl -fsS --max-time 1 http://127.0.0.1:8776/api/status >/dev/null 2>&1; then
    open http://127.0.0.1:8776
    exit 0
  fi
  sleep 1
done
printf '%s\n' 'Motion Studio did not start. See .runtime/server.log.'
exit 1
