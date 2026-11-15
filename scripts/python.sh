#!/bin/sh
# Run the project Python with its local macOS CAN library. No host setup needed.
set -eu
cd "$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)"
if [ ! -x .venv/bin/python ]; then
  printf '%s\n' 'Run uv sync first (see README.md).' >&2
  exit 1
fi
if [ "$(uname -s)" = Darwin ]; then
  if [ -z "${REBOT_PCBUSB_DIR:-}" ]; then
    REBOT_PCBUSB_DIR="$PWD/.runtime/pcbusb/PCBUSB"
    if [ ! -f "$REBOT_PCBUSB_DIR/libPCBUSB.0.13.dylib" ]; then
      mkdir -p .runtime/pcbusb
      tar -xzf third_party/pcbusb-0.13.tar.gz -C .runtime/pcbusb
    fi
    ln -sf libPCBUSB.0.13.dylib "$REBOT_PCBUSB_DIR/libPCBUSB.dylib"
    ln -sf libPCBUSB.0.13.dylib "$REBOT_PCBUSB_DIR/PCBUSB"
  fi
  if [ ! -d "$REBOT_PCBUSB_DIR" ]; then
    printf 'PCBUSB library directory does not exist: %s\n' "$REBOT_PCBUSB_DIR" >&2
    exit 1
  fi
  export DYLD_FALLBACK_LIBRARY_PATH="$REBOT_PCBUSB_DIR${DYLD_FALLBACK_LIBRARY_PATH:+:$DYLD_FALLBACK_LIBRARY_PATH}"
fi
exec .venv/bin/python "$@"
