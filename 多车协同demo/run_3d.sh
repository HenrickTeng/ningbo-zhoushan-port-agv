#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
if [[ -x .venv/bin/python ]]; then
  exec .venv/bin/python run_demo.py "$@"
fi
exec /usr/bin/python3 run_demo.py "$@"
