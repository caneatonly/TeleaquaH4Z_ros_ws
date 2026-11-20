#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE_NAME="${STONEFISH_IMAGE:-stonefish-dev}"
CODEX_STATE_DIR="${ROOT_DIR}/.codex"

XSOCK="/tmp/.X11-unix"
mkdir -p "${CODEX_STATE_DIR}"
DOCKER_ARGS=(
    --rm
    --gpus
    all
    --user
    "$(id -u):$(id -g)"
    -e
    "DISPLAY=${DISPLAY:-}"
    -e
    HOME=/home/clj
    -e
    NVIDIA_DRIVER_CAPABILITIES=all
    -v
    "${XSOCK}:${XSOCK}"
    -v
    "${CODEX_STATE_DIR}:/home/clj/.codex"
    -v
    "${ROOT_DIR}:/workspace"
    -w
    /workspace
)

shopt -s nullglob
JOYSTICK_DEVICES=(/dev/input/js*)
shopt -u nullglob
if (( ${#JOYSTICK_DEVICES[@]} > 0 )); then
    JOYSTICK_GIDS=()
    for js_device in "${JOYSTICK_DEVICES[@]}"; do
        DOCKER_ARGS+=(--device "${js_device}:${js_device}")
        js_gid="$(stat -c '%g' "${js_device}")"
        if [[ ! " ${JOYSTICK_GIDS[*]} " =~ " ${js_gid} " ]]; then
            JOYSTICK_GIDS+=("${js_gid}")
        fi
    done

    for js_gid in "${JOYSTICK_GIDS[@]}"; do
        DOCKER_ARGS+=(--group-add "${js_gid}")
    done

    SDL_JOYSTICK_DEVICE_VALUE="$(IFS=:; echo "${JOYSTICK_DEVICES[*]}")"
    DOCKER_ARGS+=(-e "SDL_JOYSTICK_DEVICE=${SDL_JOYSTICK_DEVICE_VALUE}")
fi
if [[ -t 0 && -t 1 ]]; then
    DOCKER_ARGS+=(-it)
fi

docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" "$@"
