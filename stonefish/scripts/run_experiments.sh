#!/usr/bin/env bash
set -euo pipefail

# 记录整个脚本启动时间
START_TIME=$(date +%s)

# ==============================================================================
# 快捷启动器：用于触发不同基准测试的跑批及数据处理管线
# ==============================================================================

WIND_SCRIPT="/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/baseline/wind_only/scripts/run_and_record_wind_only.sh"
FLUID_SCRIPT="/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/baseline/fluid_only/scripts/run_and_record_fluid_only.sh"
SAILING_SMOOTH_SCRIPT="/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_smooth/scripts/run_and_record_sailing_smooth.sh"
SAILING_ROUGH_SCRIPT="/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_rough/scripts/run_and_record_sailing_rough.sh"
SAILING_SIDE_SCRIPT="/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/Wind-Current/sailing_side/scripts/run_and_record_sailing_side.sh"
echo "========================================"
echo "    Stonefish 自动化实验基准测试启动器    "
echo "========================================"
echo "1) Wind Only (仅海浪/风驱动)"
echo "2) Fluid Only (仅洋流驱动)"
echo "3) Wind-Current Colinear (风流同向)"
echo "4) Wind-Current Opposing (风流逆向)"
echo "5) Wind-Current Cross (风流侧向)"
echo "========================================"
read -p "请选择要运行的实验组 [1/2/3/4/5]: " choice

if [[ "$choice" != "1" && "$choice" != "2" && "$choice" != "3" && "$choice" != "4" && "$choice" != "5" ]]; then
    echo "[错误] 无效选择，已退出。"
    exit 1
fi

if [[ "$choice" == "1" || "$choice" == "2" || "$choice" == "3" || "$choice" == "4" || "$choice" == "5" ]]; then
    read -p "请输入要运行的轮数 [按回车默认为 1, 填 0 则跳过仿真只处理数据]: " rounds
    rounds=${rounds:-1}
fi

echo ""
if [ "$choice" == "1" ]; then
    echo "[启动] 正在执行 Wind Only 管线 (轮数: $rounds)..."
    bash "$WIND_SCRIPT" "$rounds"
elif [ "$choice" == "2" ]; then
    echo "[启动] 正在执行 Fluid Only 管线 (轮数: $rounds)..."
    bash "$FLUID_SCRIPT" "$rounds"
elif [ "$choice" == "3" ]; then
    echo "[启动] 正在执行 Wind-Current Colinear 管线 (轮数: $rounds)..."
    bash "$SAILING_SMOOTH_SCRIPT" "$rounds"
elif [ "$choice" == "4" ]; then
    echo "[启动] 正在执行 Wind-Current Opposing 管线 (轮数: $rounds)..."
    bash "$SAILING_ROUGH_SCRIPT" "$rounds"
elif [ "$choice" == "5" ]; then
    echo "[启动] 正在执行 Wind-Current Cross 管线 (轮数: $rounds)..."
    bash "$SAILING_SIDE_SCRIPT" "$rounds"
fi

echo "========================================"
echo "          当前启动器任务执行完毕          "
echo "========================================"

END_TIME=$(date +%s)
TOTAL_ELAPSED=$((END_TIME - START_TIME))
HOURS=$((TOTAL_ELAPSED / 3600))
MINS=$(((TOTAL_ELAPSED % 3600) / 60))
SECS=$((TOTAL_ELAPSED % 60))
printf "\\n[DONE] 所有实验已完成！总耗时: %02d小时 %02d分钟 %02d秒\\n" "$HOURS" "$MINS" "$SECS"
