#!/bin/bash
# Teleh4z Test - NVIDIA GPU 启动脚本
# 使用 NVIDIA RTX 3070 运行仿真

# 设置 NVIDIA GPU 渲染
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia

# 获取脚本所在目录
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 可执行文件路径
EXECUTABLE="${SCRIPT_DIR}/build/Tests/Teleh4zTest"

# 检查可执行文件是否存在
if [ ! -f "$EXECUTABLE" ]; then
    echo "错误: 找不到可执行文件 $EXECUTABLE"
    echo "请先编译项目: cd build && cmake .. && make"
    exit 1
fi

echo "========================================"
echo "使用 NVIDIA GPU 运行 Teleh4z Test"
echo "========================================"

# 运行程序
"$EXECUTABLE" "$@"
