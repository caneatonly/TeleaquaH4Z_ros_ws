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
        echo "Use a clean build directory, for example:" >&2
        echo "  STONEFISH_BUILD_DIR=/tmp/stonefish-build scripts/build_tests.sh" >&2
        exit 1
    fi
}

if [[ $# -lt 1 ]]; then
    echo "Usage: scripts/run_test.sh <TestExecutableName|path> [args...]" >&2
    echo "Examples:" >&2
    echo "  scripts/run_test.sh FluidDynamicsTest" >&2
    echo "  scripts/run_test.sh build/Tests/Teleh4zTest" >&2
    echo "  STONEFISH_BUILD_DIR=/workspace/build-docker scripts/run_test.sh Teleh4zDynamicsValidation" >&2
    exit 2
fi

if [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
fi

target="$1"
shift

if [[ "${target}" == */* ]]; then
    executable="${target}"
else
    executable="${BUILD_DIR}/Tests/${target}"
fi

if [[ ! -x "${executable}" ]]; then
    echo "[ERROR] Test executable not found or not executable: ${executable}" >&2
    echo "Build tests first with: scripts/build_tests.sh" >&2
    echo "Or select another build dir with:" >&2
    echo "  STONEFISH_BUILD_DIR=/path/to/build scripts/run_test.sh ${target}" >&2
    exit 1
fi

build_dir="$(cd "$(dirname "${executable}")/.." && pwd)"
check_cache_root "${build_dir}"
export LD_LIBRARY_PATH="${build_dir}:${LD_LIBRARY_PATH:-}"

exec "${executable}" "$@"
