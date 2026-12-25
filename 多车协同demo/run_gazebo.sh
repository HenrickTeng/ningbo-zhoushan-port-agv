#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
PHASE="${1:-3}"
GZ_ENV="${GZ_ENV:-/home/henrick/.local/gz-harmonic}"

if [[ -x "$GZ_ENV/bin/gz" ]]; then
  export PATH="$GZ_ENV/bin:$PATH"
  export LD_LIBRARY_PATH="$GZ_ENV/lib:${LD_LIBRARY_PATH:-}"
  PYTHON_GZ="$GZ_ENV/bin/python"
elif command -v gz >/dev/null 2>&1; then
  PYTHON_GZ="$(command -v python3)"
else
  echo "还没有找到 gz。先安装 Gazebo Harmonic，或运行 ./run_3d.sh 打开自带三维窗口。"
  exit 1
fi

/usr/bin/python3 "$ROOT/gazebo/generate_world.py" --phase "$PHASE"
WORLD="$ROOT/gazebo/worlds/phase${PHASE}.sdf"

cleanup() {
  if [[ -n "${GZ_PID:-}" ]]; then kill "$GZ_PID" 2>/dev/null || true; fi
  if [[ -n "${CTRL_PID:-}" ]]; then kill "$CTRL_PID" 2>/dev/null || true; fi
}
trap cleanup EXIT

gz sim -r "$WORLD" &
GZ_PID=$!
sleep 5
gz service -s /gui/move_to --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: "ground"' >/dev/null || true
"$PYTHON_GZ" "$ROOT/gazebo/fleet_gz.py" --phase "$PHASE" &
CTRL_PID=$!
wait "$GZ_PID"
