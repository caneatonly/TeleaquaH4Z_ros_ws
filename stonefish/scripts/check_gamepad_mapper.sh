#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CHECK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/stonefish-gamepad.XXXXXX")"
trap 'rm -rf "${CHECK_DIR}"' EXIT
"${CXX:-c++}" -std=c++20 -Wall -Wextra -pedantic \
    "${ROOT_DIR}/Tests/common/GamepadCommandMapper.cpp" \
    "${ROOT_DIR}/Tests/common/GamepadCommandMapperCheck.cpp" \
    -o "${CHECK_DIR}/gamepad-mapper-check"
"${CHECK_DIR}/gamepad-mapper-check"
