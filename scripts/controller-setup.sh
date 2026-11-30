#!/bin/sh
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)"
if [ ! -x .runtime/controller-venv/bin/python ]; then
  uv venv --python 3.11 .runtime/controller-venv
fi
uv pip install --python .runtime/controller-venv/bin/python -r requirements-controller.txt
