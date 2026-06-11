#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
MODEL_DIR="${ROOT_DIR}/src/descripe/models"
WORLD_FILE="${ROOT_DIR}/src/descripe/worlds/descripe_test.world"

export IGN_GAZEBO_RESOURCE_PATH="${MODEL_DIR}${IGN_GAZEBO_RESOURCE_PATH:+:${IGN_GAZEBO_RESOURCE_PATH}}"

exec ign gazebo -v 4 "${WORLD_FILE}"
