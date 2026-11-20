#!/usr/bin/env bash
# 迁移 Docker 数据目录到 /home 分区
# 使用: sudo bash scripts/migrate_docker_to_home.sh

set -euo pipefail

NEW_ROOT="/home/clj/docker-data"
OLD_ROOT="/var/lib/docker"
DAEMON_JSON="/etc/docker/daemon.json"

echo "=== 1. 停止 Docker 及容器 ==="
systemctl stop docker.socket 2>/dev/null || true
systemctl stop docker 2>/dev/null || true
sleep 2

echo "=== 2. 确认 Docker 已停止 ==="
if systemctl is-active --quiet docker 2>/dev/null; then
    echo "ERROR: Docker 仍在运行，请手动停止"
    exit 1
fi
echo "Docker 已停止"

echo "=== 3. 创建新数据目录 ==="
mkdir -p "${NEW_ROOT}"

echo "=== 4. 同步旧数据到新位置 ==="
if [ -d "${OLD_ROOT}/overlay2" ]; then
    rsync -aP "${OLD_ROOT}/" "${NEW_ROOT}/"
    echo "数据同步完成"
else
    echo "旧目录为空或不存在 overlay2，跳过同步"
fi

echo "=== 5. 配置 Docker daemon.json ==="
if [ -f "${DAEMON_JSON}" ]; then
    # 备份原配置
    cp "${DAEMON_JSON}" "${DAEMON_JSON}.bak.$(date +%Y%m%d%H%M%S)"
    # 添加或更新 data-root
    python3 -c "
import json
with open('${DAEMON_JSON}') as f:
    cfg = json.load(f)
cfg['data-root'] = '${NEW_ROOT}'
with open('${DAEMON_JSON}', 'w') as f:
    json.dump(cfg, f, indent=2)
print('daemon.json 已更新')
"
else
    echo "{\n  \"data-root\": \"${NEW_ROOT}\"\n}" > "${DAEMON_JSON}"
    echo "daemon.json 已创建"
fi

echo "=== 6. 重启 Docker ==="
systemctl start docker
sleep 3

echo "=== 7. 验证迁移结果 ==="
echo ""
docker info 2>/dev/null | grep "Docker Root Dir"
echo ""
df -h "${NEW_ROOT}" | tail -1
echo ""
du -sh "${NEW_ROOT}" 2>/dev/null

echo ""
echo "=== 迁移完成 ==="
echo "新 Docker 数据目录: ${NEW_ROOT}"
echo "旧目录仍保留在 ${OLD_ROOT}，确认无误后可删除："
echo "  sudo rm -rf ${OLD_ROOT}"
