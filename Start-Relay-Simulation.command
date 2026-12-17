#!/bin/sh
set -eu
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"
for python in work/sim-venv/bin/python .venv/bin/python python3; do
    if "$python" -c 'import cv2.aruco, numpy, simple_pid' 2>/dev/null; then
        exec "$python" -m perception.relay_sim "$@"
    fi
done
if command -v uv >/dev/null; then
    exec uv run --locked --extra vision python -m perception.relay_sim "$@"
fi
echo "Install the vision dependencies first. See SIMULATION.md." >&2
exit 1
