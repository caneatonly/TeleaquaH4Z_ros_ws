#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -n "${STONEFISH_BUILD_DIR:-}" ]]; then
    BUILD_DIR="${STONEFISH_BUILD_DIR}"
elif [[ "${ROOT_DIR}" == "/workspace" ]]; then
    BUILD_DIR="${ROOT_DIR}/build-docker"
else
    BUILD_DIR="${ROOT_DIR}/build"
fi

if [[ $# -lt 1 ]]; then
    echo "Usage: scripts/sim.sh <TestExecutableName> [args...]" >&2
    echo "Examples:" >&2
    echo "  scripts/sim.sh Teleh4zDynamicsValidation" >&2
    echo "  scripts/sim.sh Teleh4zDynamicsValidation --headless --wave 0.3 --duration 8" >&2
    echo "  scripts/sim.sh FluidDynamicsTest" >&2
    echo "  scripts/sim.sh Teleh4zVelocityControlTest" >&2
    exit 2
fi

target="$1"
shift

if [[ "${target}" == */* ]]; then
    echo "[ERROR] Pass a CMake target name, not a path: ${target}" >&2
    echo "        Example: scripts/sim.sh Teleh4zDynamicsValidation" >&2
    exit 2
fi

if [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    source /opt/ros/humble/setup.bash
    set -u
else
    echo "[ERROR] ROS2 Humble setup file was not found at /opt/ros/humble/setup.bash" >&2
    echo "Install dependencies with: scripts/setup_ubuntu22_dev.sh" >&2
    exit 1
fi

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
        echo "Use a clean build directory or remove the stale cache." >&2
        exit 1
    fi
}

mkdir -p "${BUILD_DIR}"
check_cache_root "${BUILD_DIR}"

cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" -DBUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build "${BUILD_DIR}" --target "${target}" -j"$(nproc)"

if [[ ("${target}" == "Teleh4zGroundTest" || "${target}" == "Teleh4zVelocityControlTest") && "${TELEH4Z_USE_SPORT_ENV:-1}" != "0" ]]; then
    sport_env="${ROOT_DIR}/user/teleh4z_sport_env.sh"
    if [[ -f "${sport_env}" ]]; then
        set +u
        source "${sport_env}"
        set -u
        echo "[INFO] Loaded Teleh4z sport profile: ${sport_env}"
    else
        echo "[WARN] Teleh4z sport profile not found: ${sport_env}" >&2
    fi
fi

if [[ "${target}" == "Teleh4zOceanVelocityControlTest" ]]; then
    hydro_log_stamp="$(date +%Y%m%d_%H%M%S)"
    export SF_SURFACE_DAMPING_FORCE_WEIGHT_LIMIT="${SF_SURFACE_DAMPING_FORCE_WEIGHT_LIMIT:-10}"
    export SF_SURFACE_DAMPING_TORQUE_LEVER_SCALE="${SF_SURFACE_DAMPING_TORQUE_LEVER_SCALE:-0.15}"
    export SF_SURFACE_DAMPING_DEPTH_LIMIT="${SF_SURFACE_DAMPING_DEPTH_LIMIT:-0.5}"
    export SF_HYDRO_LOG="${SF_HYDRO_LOG:-1}"
    export SF_HYDRO_LOG_PATH="${SF_HYDRO_LOG_PATH:-${ROOT_DIR}/Tests/Teleh4zOceanVelocityControlTest/csv/teleh4z_hydro_wave04_limited_${hydro_log_stamp}.csv}"
    export SF_HYDRO_LOG_STRIDE="${SF_HYDRO_LOG_STRIDE:-1}"
    echo "[INFO] Teleh4z ocean defaults: hydro log=${SF_HYDRO_LOG}, stride=${SF_HYDRO_LOG_STRIDE}, path=${SF_HYDRO_LOG_PATH}, surface damping weight limit=${SF_SURFACE_DAMPING_FORCE_WEIGHT_LIMIT}, torque lever scale=${SF_SURFACE_DAMPING_TORQUE_LEVER_SCALE}, depth limit=${SF_SURFACE_DAMPING_DEPTH_LIMIT}"
fi

if [[ "${target}" == "Teleh4zZAxisCrossDomainTest" ]]; then
    has_duration_arg=0
    for arg in "$@"; do
        if [[ "${arg}" == "--duration" ]]; then
            has_duration_arg=1
            break
        fi
    done
    export SF_ZAXIS_CSV_DIR="${SF_ZAXIS_CSV_DIR:-${ROOT_DIR}/Tests/Teleh4zZAxisCrossDomainTest/csv}"
    export SF_ZAXIS_CSV_LOG="${SF_ZAXIS_CSV_LOG:-1}"
    if [[ "${has_duration_arg}" == "0" ]]; then
        export SF_AUTOTEST_DURATION=25
    fi
    echo "[INFO] Teleh4z Z-axis CSV log=${SF_ZAXIS_CSV_LOG}, dir=${SF_ZAXIS_CSV_DIR}, duration=${SF_AUTOTEST_DURATION:-from_args}s"
fi

export STONEFISH_BUILD_DIR="${BUILD_DIR}"
exec "${ROOT_DIR}/scripts/run_test.sh" "${target}" "$@"
