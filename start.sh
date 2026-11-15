#!/bin/sh
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)"
if [ ! -x .venv/bin/python ]; then
  printf '%s\n' 'Run uv sync and npm ci first (see README.md).'
  exit 1
fi
if [ ! -d node_modules ]; then npm ci --no-audit --no-fund; fi
npm run build
exec ./scripts/python.sh -m rebot_planner.server "$@"
