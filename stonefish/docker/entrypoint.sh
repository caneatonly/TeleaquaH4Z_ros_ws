#!/usr/bin/env bash
set -euo pipefail

set +u
source /opt/ros/humble/setup.bash
set -u

if [[ "${1:-}" == "build" ]]; then
    mkdir -p /workspace/build-docker
    cd /workspace/build-docker
    cmake .. -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
    cmake --build . -j"$(nproc)"
    exit 0
fi

if [[ "${1:-}" == "test-build" ]]; then
    mkdir -p /workspace/build-docker
    cd /workspace/build-docker
    cmake .. -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
    cmake --build . -j"$(nproc)"
    ls -1 /workspace/build-docker/Tests
    exit 0
fi

exec "$@"
