#!/usr/bin/env bash
set -euo pipefail

# 用法：
# cd stonefish_base/scripts
# bash run_batch_and_record.sh 10
# bash run_batch_and_record.sh 0  (跳过仿真，直接处理数据)
# 不传参默认 1 次

N="${1:-1}"

ROOT="/home/clj/stonefish_base"
BATCH="$ROOT/scripts/fluid_only.sh"

if [ "$N" -gt 0 ]; then
  for ((i=1; i<=N; i++)); do
    echo "[INFO] round $i/$N: run fluid_only.sh"
    bash "$BATCH"
  done
  echo "[INFO] 所有仿真测试完成，开始自动处理实验数据..."
else
  echo "[INFO] 设定轮数为 0，跳过仿真环节，直接开始处理实验数据..."
fi

# 激活 Python 虚拟环境并进入 scripts 目录
source "$ROOT/.venv/bin/activate"
cd "$ROOT/scripts"

echo "[INFO] 1/3: 运行 exp_csv.py 提取并计算跨域评分..."
python exp_csv.py

echo "[INFO] 2/3: 运行 average_csv.py 计算多次实验平均值..."
python average_csv.py

echo "[INFO] 3/3: 运行 plot_contour_fluid.py 生成最终极坐标云图..."
python plot_contour_fluid.py

echo "[INFO] 整个批处理与数据处理管线全部执行完毕！"
