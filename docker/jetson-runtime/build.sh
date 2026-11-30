#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

export VCS_REF="${VCS_REF:-$(git -C "$REPO_DIR" rev-parse HEAD)}"
export BUILD_DATE="${BUILD_DATE:-$(date -u +%Y-%m-%dT%H:%M:%SZ)}"
export HOST_UID="${HOST_UID:-$(id -u)}"
export HOST_GID="${HOST_GID:-$(id -g)}"

docker compose \
  --project-directory "$SCRIPT_DIR" \
  --file "$SCRIPT_DIR/compose.yaml" \
  build robot

echo "Built ${ROBOT_IMAGE:-ghcr.io/alexiswiasmitinow/horseshitbot-jetson:dev}"
echo "No robot container was started."
