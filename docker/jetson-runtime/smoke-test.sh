#!/usr/bin/env bash
set -euo pipefail

test "$(dpkg --print-architecture)" = "arm64"
test -r /opt/horseshitbot/setup.bash
test -r /opt/horseshitbot/share/horseshitbot/launch/robot_launch.py
test -r /opt/horseshitbot/share/horseshitbot/config/battery_modbus.yaml
test -r "${ROBOT_PARAMS_FILE}"
test -r /home/hsb/.config/horseshitbot/controller_config.json
test -w /home/hsb/rosbags
test -w /home/hsb/log
test -w /home/hsb/models
test -w /data/calibration

required=(
  bag_recorder_node
  battery_modbus_node
  gamepad_teleop_node
  imu_node
  lidar_node
  mks_bus_node
  status_screen_node
  web_dashboard_node
  wheel_driver_node
)
available="$(ros2 pkg executables horseshitbot)"
for executable in "${required[@]}"; do
  if ! grep -Eq "^horseshitbot[[:space:]]+${executable}$" <<<"${available}"; then
    echo "Missing installed executable: ${executable}" >&2
    exit 1
  fi
done

python3 - <<'PY'
import fastapi
import pymodbus
import serial
from PIL import Image
import smbus2

assert fastapi.__version__
assert pymodbus.__version__
assert serial.VERSION
assert Image
assert smbus2
PY

echo "Jetson runtime validation passed; no ROS nodes or hardware were started."
