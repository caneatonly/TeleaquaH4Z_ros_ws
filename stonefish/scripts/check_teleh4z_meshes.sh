#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA_DIR="${ROOT_DIR}/Tests/Data"

required=(
    teleh4z_body.obj
    teleh4z_buoyancy_shell.obj
    teleh4z_arm_left.obj
    teleh4z_arm_right.obj
    teleh4z_waterprop.obj
    teleh4z_airprop_leftfront.obj
    teleh4z_airprop_leftback.obj
    teleh4z_airprop_rightfront.obj
    teleh4z_airprop_rightback.obj
)

missing=()
for file in "${required[@]}"; do
    if [[ ! -f "${DATA_DIR}/${file}" ]]; then
        missing+=("${file}")
    fi
done

if (( ${#missing[@]} > 0 )); then
    echo "[ERROR] Missing Teleh4z mesh files in ${DATA_DIR}:"
    printf '  - %s\n' "${missing[@]}"
    echo
    echo "Preferred fix: copy/generate real meshes from teleaqua-resources."
    echo "Smoke-test fallback: scripts/generate_teleh4z_placeholder_meshes.py"
    exit 1
fi

echo "[OK] Teleh4z mesh files are present."
