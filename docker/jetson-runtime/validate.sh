#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
BUILD=false

if [[ "${1:-}" == "--build" ]]; then
  BUILD=true
elif [[ $# -ne 0 ]]; then
  echo "Usage: $0 [--build]" >&2
  exit 2
fi

for script in "$SCRIPT_DIR"/*.sh; do
  bash -n "$script"
done

docker compose \
  --project-directory "$SCRIPT_DIR" \
  --file "$SCRIPT_DIR/compose.yaml" \
  config --quiet
docker compose \
  --project-directory "$SCRIPT_DIR" \
  --file "$SCRIPT_DIR/compose.yaml" \
  --file "$SCRIPT_DIR/compose.hardware.yaml" \
  config --quiet
docker compose \
  --project-directory "$SCRIPT_DIR" \
  --file "$SCRIPT_DIR/compose.yaml" \
  --file "$SCRIPT_DIR/compose.hardware.yaml" \
  --file "$SCRIPT_DIR/compose.odrive.yaml" \
  config --quiet

python3 -m unittest discover -s "$REPO_DIR/test" -p test_docker_jetson_runtime.py

if [[ "$BUILD" == "true" ]]; then
  "$SCRIPT_DIR/build.sh"
  docker compose \
    --project-directory "$SCRIPT_DIR" \
    --file "$SCRIPT_DIR/compose.yaml" \
    run --rm --no-deps robot

  test_image="${ROBOT_TEST_IMAGE:-horseshitbot-jetson:test}"
  docker build \
    --file "$SCRIPT_DIR/Dockerfile" \
    --target test \
    --build-arg "L4T_BASE_IMAGE=${L4T_BASE_IMAGE:-nvcr.io/nvidia/l4t-base:r36.4.0}" \
    --tag "$test_image" \
    "$REPO_DIR"
  docker run --rm \
    --network none \
    --read-only \
    --cap-drop ALL \
    --security-opt no-new-privileges \
    --tmpfs /tmp:rw,nosuid,nodev,size=512m \
    --tmpfs /home/hsb:rw,nosuid,nodev,size=128m \
    --env ROBOT_MODE=test \
    "$test_image"
fi

echo "Jetson container checks passed. Hardware runtime was not started."
