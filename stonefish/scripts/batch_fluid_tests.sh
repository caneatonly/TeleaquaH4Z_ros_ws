#!/usr/bin/env bash
set -euo pipefail

# 用法：
# cd stonefish_base/scripts
# bash batch_fluid_tests.sh

CPP="/home/clj/stonefish_base/Tests/FluidDynamicsTest/FluidDynamicsTestManager.cpp"
BUILD_DIR="/home/clj/stonefish_base/build/Tests"
RUN_SECONDS=7   # 每轮仿真自动结束时间（秒）

# === 新增：为本次整个脚本执行生成唯一实验目录名（带时间戳） ===
EXP_NAME="EXP_$(date +"%Y%m%d_%H%M%S")"
echo "=== 本次批量测试数据将保存到: $EXP_NAME ==="

# 波高梯度（米）
WAVES=(0.3 0.4 0.5 0.6 0.7 0.8 0.9 1.0 1.1 1.2) 

# 洋流方向（单位向量）：0~360度，步长45度
DIRS=(
  "1.0,0.0,0.0"         # 0°
  "0.7071,0.7071,0.0"   # 45°
  "0.0,1.0,0.0"         # 90°
  "-0.7071,0.7071,0.0"  # 135°
  "-1.0,0.0,0.0"        # 180°
  "-0.7071,-0.7071,0.0" # 225°
  "0.0,-1.0,0.0"        # 270°
  "0.7071,-0.7071,0.0"  # 315°
)
ANGLES=(0 45 90 135 180 225 270 315)

update_cpp() {
# === 修改：传入第四个参数 EXP_NAME ===
python3 - "$1" "$2" "$3" "$4" <<'PY'
import re, sys
CPP = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/FluidDynamicsTestManager.cpp"
wave = sys.argv[1]
vec  = sys.argv[2]
tag  = sys.argv[3]
exp_name = sys.argv[4]

with open(CPP, "r", encoding="utf-8") as f:
    s = f.read()

s = re.sub(r'wave_height\s*=\s*[-+]?[0-9]*\.?[0-9]+;',
           f'wave_height = {wave};', s)

s = re.sub(
    r'getOcean\(\)->AddVelocityField\(\s*new\s+sf::Uniform\(\s*sf::Vector3\([^)]*\)\s*\)\s*\);\s*//.*$',
    f'getOcean()->AddVelocityField(new sf::Uniform(sf::Vector3({vec})));// auto-updated',
    s,
    flags=re.M
)

s = re.sub(r'log_file_name\s*=\s*".*?";',
           f'log_file_name = "robust_{tag}";', s)

# === 新增：正则替换日志目录 EXP 名称 ===
s = re.sub(
    r'(const\s+std::string\s+log_dir\s*=\s*".*?/experiment_log/OCEANS/)[^"]*(";)',
    rf'\g<1>{exp_name}\g<2>',
    s
)

with open(CPP, "w", encoding="utf-8") as f:
    f.write(s)
PY
}

# 进度条函数
progress_bar() {
  local current=$1 total=$2 width=30
  local filled=$(( current * width / total ))
  local empty=$(( width - filled ))
  local percent=$(( current * 100 / total ))
  printf "\r[%-*s%*s] %3d%% (%d/%d)" \
    "$filled" "$(printf "%0.s#" $(seq 1 $filled))" \
    "$empty" "" "$percent" "$current" "$total"
}

current_pid=""
on_sigint() {
  if [[ -n "${current_pid}" ]] && kill -0 "${current_pid}" 2>/dev/null; then
    echo "[INT] stopping current simulation (pgid=${current_pid})"
    kill -INT "-${current_pid}" 2>/dev/null || true
    wait "${current_pid}" 2>/dev/null || true
    current_pid=""
  fi
  return 0
}
trap on_sigint INT

cd "$BUILD_DIR"

total=$(( ${#WAVES[@]} * ${#DIRS[@]} ))
count=0

for i in "${!DIRS[@]}"; do
    vec="${DIRS[$i]}"
    ang="${ANGLES[$i]}"
    for wave in "${WAVES[@]}"; do
        count=$((count+1))
        progress_bar "$count" "$total"
        echo

        tag="a${ang}_w${wave}"
        echo "[UPDATE] wave=${wave} vec=${vec} tag=${tag}"
        # === 修改：调用时传入 EXP_NAME ===
        update_cpp "$wave" "$vec" "$tag" "$EXP_NAME"


        echo "[BUILD] $tag"
        make -j16

        echo "[RUN] $tag (auto stop in ${RUN_SECONDS}s, headless)"
        setsid ./FluidDynamicsTest &
        current_pid=$!
        sleep "${RUN_SECONDS}"
        kill -INT "-${current_pid}" 2>/dev/null || true
        wait "${current_pid}" || true
        current_pid=""
    done
done

echo
echo "[DONE] All runs finished."