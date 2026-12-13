#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$project_dir/.venv-jerry/bin/python" "$project_dir/AURA/main.py" --gui --phone-camera "$@"
