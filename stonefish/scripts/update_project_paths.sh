#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# 批量路径修改脚本
# 用法：直接运行 bash update_project_paths.sh
# 你可以在这里指定要替换的旧路径和新路径
# ==============================================================================

# 项目根路径（仅用于定位文件，不做替换）
PROJECT_ROOT="/home/clj/stonefish_base"

# 需要修改内部的日志存储目录节点（如更换场景）
OLD_LOG_DIR="baseline/wind_only"
NEW_LOG_DIR="baseline/fluid_only" # ← TODO: 将这里修改为你想要测试的新场景名称

# 定义需要扫描替换的特定文件
FILES=(
    "${PROJECT_ROOT}/scripts/fluid_only.sh"
    "${PROJECT_ROOT}/scripts/average_csv.py"
    "${PROJECT_ROOT}/scripts/plot_contour.py"
    "${PROJECT_ROOT}/scripts/exp_csv.py"
    "${PROJECT_ROOT}/Tests/FluidDynamicsTest/FluidDynamicsTestManager.cpp"
)

echo "=== 开始批量修改文件中的日志路径 ==="

for file in "${FILES[@]}"; do
    if [[ -f "$file" ]]; then
        # 替换特定的日志节点名
        if [[ "$OLD_LOG_DIR" != "$NEW_LOG_DIR" ]]; then
            sed -i "s#${OLD_LOG_DIR}#${NEW_LOG_DIR}#g" "$file"
            echo "[已更新日志目录] $file"
        fi
    else
        echo "[警告] 找不到文件，跳过: $file"
    fi
done

echo "=== 全部替换完成！ ==="
