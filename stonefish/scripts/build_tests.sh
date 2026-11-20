#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${STONEFISH_BUILD_DIR:-${ROOT_DIR}/build}"

check_cache_root() {
    local build_dir="$1"
    local cache="${build_dir}/CMakeCache.txt"
    if [[ ! -f "${cache}" ]]; then
        return 0
    fi

    local cached_root
    cached_root="$(awk -F= '/^CMAKE_HOME_DIRECTORY:INTERNAL=/ {print $2}' "${cache}")"
    if [[ -n "${cached_root}" && "${cached_root}" != "${ROOT_DIR}" ]]; then
        echo "[ERROR] Stale CMake cache detected: ${cache}" >&2
        echo "        Cache source: ${cached_root}" >&2
        echo "        Current src:  ${ROOT_DIR}" >&2
        echo "Use a clean build directory instead, for example:" >&2
        echo "  STONEFISH_BUILD_DIR=/tmp/stonefish-build scripts/build_tests.sh" >&2
        exit 1
    fi
}

if [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
else
    echo "[ERROR] ROS2 Humble setup file was not found at /opt/ros/humble/setup.bash" >&2
    echo "Install dependencies with: scripts/setup_ubuntu22_dev.sh" >&2
    exit 1
fi

mkdir -p "${BUILD_DIR}"
check_cache_root "${BUILD_DIR}"
cd "${BUILD_DIR}"

cmake "${ROOT_DIR}" -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build . -j"$(nproc)"

echo
echo "[OK] Test executables are available in ${BUILD_DIR}/Tests"
