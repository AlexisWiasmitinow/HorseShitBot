#!/usr/bin/env bash
set -euo pipefail

case "${ROBOT_MODE:-validate}" in
  validate|test)
    exit 0
    ;;
  run)
    ;;
  *)
    exit 1
    ;;
esac

test -f /run/horseshitbot/runtime-starting
pgrep -f "ros2 launch horseshitbot robot_launch.py" >/dev/null

# The dashboard is part of the required full runtime. This check is read-only
# and never invokes a ROS service or hardware command.
python3 - <<'PY'
import socket

with socket.create_connection(("127.0.0.1", 8080), timeout=2):
    pass
PY
