#!/usr/bin/env bash
set -euo pipefail
bridge_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$bridge_dir")"
exec "$project_dir/.venv-autodrive-socketio/bin/python" -u "$bridge_dir/receiver.py" "$@"
