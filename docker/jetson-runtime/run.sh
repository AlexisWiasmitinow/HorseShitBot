#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
BASE_ARGS=(
  --project-directory "$SCRIPT_DIR"
  --file "$SCRIPT_DIR/compose.yaml"
)
HARDWARE_ARGS=(
  "${BASE_ARGS[@]}"
  --file "$SCRIPT_DIR/compose.hardware.yaml"
)

usage() {
  cat <<'EOF'
Usage:
  ./run.sh validate
  ./run.sh status
  ./run.sh up --confirm-safe-stop [--odrive]
  ./run.sh down --confirm-safe-stop [--odrive]

`up` never stops a host ROS stack. It refuses to run until the operator has
safely stopped that stack and supplied the explicit confirmation token.
EOF
}

command="${1:-}"
shift || true
confirmed=false
odrive=false
for arg in "$@"; do
  case "$arg" in
    --confirm-safe-stop) confirmed=true ;;
    --odrive) odrive=true ;;
    *) echo "Unknown argument: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ "$odrive" == "true" ]]; then
  HARDWARE_ARGS+=(--file "$SCRIPT_DIR/compose.odrive.yaml")
fi

case "$command" in
  validate)
    exec docker compose "${BASE_ARGS[@]}" run --rm --no-deps robot
    ;;
  status)
    exec docker compose "${HARDWARE_ARGS[@]}" ps
    ;;
  up)
    if [[ "$confirmed" != "true" ]]; then
      echo "Refusing hardware startup without --confirm-safe-stop." >&2
      exit 3
    fi
    if pgrep -f \
      "ros2 launch horseshitbot|ros2 run horseshitbot|/install/horseshitbot/lib/horseshitbot/" \
      >/dev/null; then
      echo "Refusing startup: a host HorseShitBot ROS stack is active." >&2
      exit 4
    fi

    required=(
      "${MKS_DEVICE:-/dev/mksbus}"
      "${LIDAR_DEVICE:-/dev/lidar}"
      "${IMU_DEVICE:-/dev/i2c-7}"
      "${TFT_SPI_DEVICE:-/dev/spidev0.0}"
      "${GPIOCHIP0_DEVICE:-/dev/gpiochip0}"
      /dev/bus/usb
      /dev/input
      /run/dbus/system_bus_socket
    )
    if [[ "$odrive" == "true" ]]; then
      required+=("${ODRIVE_DEVICE:-/dev/odrive}")
    fi
    for path in "${required[@]}"; do
      if [[ ! -e "$path" ]]; then
        echo "Required hardware path is missing: $path" >&2
        exit 5
      fi
    done
    if command -v fuser >/dev/null && fuser "${MKS_DEVICE:-/dev/mksbus}" >/dev/null 2>&1; then
      echo "Refusing startup: ${MKS_DEVICE:-/dev/mksbus} already has an owner." >&2
      exit 6
    fi

    "$SCRIPT_DIR/prepare-state.sh"
    exec docker compose "${HARDWARE_ARGS[@]}" up --no-recreate robot
    ;;
  down)
    if [[ "$confirmed" != "true" ]]; then
      echo "Refusing hardware shutdown without --confirm-safe-stop." >&2
      exit 3
    fi
    exec docker compose "${HARDWARE_ARGS[@]}" down --timeout 30
    ;;
  -h|--help|"")
    usage
    ;;
  *)
    echo "Unknown command: $command" >&2
    usage >&2
    exit 2
    ;;
esac
