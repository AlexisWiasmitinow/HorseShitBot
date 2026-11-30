#!/usr/bin/env bash
set -euo pipefail

source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /opt/horseshitbot/setup.bash

bool_value() {
  case "${1,,}" in
    true|false) printf '%s' "${1,,}" ;;
    *) echo "Invalid boolean value: $1" >&2; exit 64 ;;
  esac
}

case "${ROBOT_MODE:-validate}" in
  validate)
    exec /usr/local/bin/hsb-container-smoke-test
    ;;
  test)
    if [[ ! -d /workspace/test ]]; then
      echo "The test image target is required for ROBOT_MODE=test." >&2
      exit 65
    fi
    cd /workspace
    exec python3 -m unittest discover \
      -s test \
      -p "${CONTAINER_TEST_PATTERN:-test_docker_jetson_runtime.py}"
    ;;
  run)
    ;;
  *)
    echo "ROBOT_MODE must be validate, test, or run." >&2
    exit 64
    ;;
esac

if [[ "${ALLOW_HARDWARE_RUNTIME:-no}" != "yes" ]]; then
  echo "Refusing hardware runtime: set ALLOW_HARDWARE_RUNTIME=yes explicitly." >&2
  exit 66
fi

ENABLE_CAMERA="$(bool_value "${ENABLE_CAMERA:-true}")"
ENABLE_MKS="$(bool_value "${ENABLE_MKS:-true}")"
ENABLE_LIDAR="$(bool_value "${ENABLE_LIDAR:-true}")"
ENABLE_BATTERY="$(bool_value "${ENABLE_BATTERY:-true}")"
ENABLE_IMU="$(bool_value "${ENABLE_IMU:-true}")"

if [[ ! -r "${ROBOT_PARAMS_FILE}" ]]; then
  echo "Robot parameter file is not readable: ${ROBOT_PARAMS_FILE}" >&2
  exit 67
fi
if [[ "${ENABLE_BATTERY}" == "true" && "${ENABLE_MKS}" != "true" ]]; then
  echo "Battery monitoring requires the shared MKS bus service." >&2
  exit 68
fi
if [[ "${ENABLE_MKS}" == "true" && ! -c /dev/mksbus ]]; then
  echo "Required shared MKS bus device is unavailable: /dev/mksbus" >&2
  exit 69
fi

# The lock directory is a host bind mount shared by all container revisions.
# The host-side launcher separately refuses to start while a host ROS stack is
# active. This lock prevents two container runtimes from owning /dev/mksbus.
mkdir -p /run/lock/horseshitbot
exec 9>/run/lock/horseshitbot/mksbus.lock
if [[ "${ENABLE_MKS}" == "true" ]] && ! flock -n 9; then
  echo "Another container runtime owns the MKS bus lock." >&2
  exit 70
fi

touch /run/horseshitbot/runtime-starting

exec ros2 launch horseshitbot robot_launch.py \
  enable_camera:="${ENABLE_CAMERA}" \
  enable_mks:="${ENABLE_MKS}" \
  enable_lidar:="${ENABLE_LIDAR}" \
  enable_battery:="${ENABLE_BATTERY}" \
  enable_imu:="${ENABLE_IMU}" \
  params_file:="${ROBOT_PARAMS_FILE}"
