#!/bin/sh
# Offline only. Does not load the CAN shim or start/connect/restart Motion Studio.
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)"
export UV_CACHE_DIR="$PWD/.runtime/uv-cache"
if [ "${1:-}" = "--install" ]; then
  uv venv .runtime/physics-venv --python .venv/bin/python
  uv pip install --python .runtime/physics-venv/bin/python -r requirements-physics.lock
  exit
fi
if [ ! -x .runtime/physics-venv/bin/python ]; then
  printf '%s\n' 'Install the optional physics tools with ./scripts/physics.sh --install' >&2
  exit 1
fi
exec .runtime/physics-venv/bin/python "$@"
