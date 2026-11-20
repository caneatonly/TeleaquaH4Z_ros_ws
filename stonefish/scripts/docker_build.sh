#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE_NAME="${STONEFISH_IMAGE:-stonefish-dev}"
NETWORK="${STONEFISH_DOCKER_BUILD_NETWORK:-host}"

BUILD_ARGS=(--network "${NETWORK}" -t "${IMAGE_NAME}")

if [[ -n "${UBUNTU_MIRROR:-}" ]]; then
    BUILD_ARGS+=(--build-arg "UBUNTU_MIRROR=${UBUNTU_MIRROR}")
fi

docker build "${BUILD_ARGS[@]}" "${ROOT_DIR}"

echo
echo "[OK] Built Docker image: ${IMAGE_NAME}"
