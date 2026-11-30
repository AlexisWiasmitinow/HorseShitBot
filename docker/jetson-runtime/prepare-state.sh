#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

STATE_ROOT="${ROBOT_STATE_ROOT:-$HOME/.local/share/horseshitbot-container}"
CONFIG_DIR="${ROBOT_CONFIG_DIR:-$STATE_ROOT/config}"
CALIBRATION_DIR="${CALIBRATION_DIR:-$STATE_ROOT/calibration}"
LOG_DIR="${ROBOT_LOG_DIR:-$HOME/.local/state/horseshitbot-container/log}"
LOCK_DIR="${ROBOT_LOCK_DIR:-$HOME/.local/state/horseshitbot-container/lock}"
ROSBAG_DIR="${ROSBAG_DIR:-$HOME/rosbags}"
MODEL_DIR="${MODEL_DIR:-$HOME/models}"

umask 027
mkdir -p \
  "$CONFIG_DIR/controller" \
  "$CALIBRATION_DIR" \
  "$LOG_DIR" \
  "$LOCK_DIR" \
  "$ROSBAG_DIR" \
  "$MODEL_DIR"

copy_if_absent() {
  local source="$1"
  local destination="$2"
  if [[ ! -e "$destination" ]]; then
    cp --preserve=mode "$source" "$destination"
    echo "Created $destination"
  else
    echo "Preserved existing $destination"
  fi
}

copy_if_absent \
  "$REPO_DIR/src/horseshitbot/config/params.yaml" \
  "$CONFIG_DIR/params.yaml"
copy_if_absent \
  "$REPO_DIR/src/horseshitbot/config/battery_modbus.yaml" \
  "$CONFIG_DIR/battery_modbus.yaml"
copy_if_absent \
  "$REPO_DIR/src/horseshitbot/config/controller_config.json" \
  "$CONFIG_DIR/controller/controller_config.json"

cat <<EOF
Container state prepared without changing production startup:
  config:      $CONFIG_DIR
  calibration: $CALIBRATION_DIR
  recordings:  $ROSBAG_DIR
  models:      $MODEL_DIR
  logs:        $LOG_DIR
  lock:        $LOCK_DIR
EOF
