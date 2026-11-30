#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SIDE="${SIDE:-right}"
case "${SIDE}" in
  left|right) ;;
  *) echo "SIDE 只支持 left/right,got: ${SIDE}" >&2; exit 1 ;;
esac

# Reuse Nero's environment setup and driver guard, but select upright mounting.
export LAUNCH_FILE=demo_nero_horizontal.launch.py
exec bash "${SCRIPT_DIR}/start_dual_nero_python.sh" "side:=${SIDE}" "$@"
