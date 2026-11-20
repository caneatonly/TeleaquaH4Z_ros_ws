#!/usr/bin/env bash
# 迁移 containerd 数据目录到 /home 分区（通过 symlink）
# 使用: sudo bash scripts/migrate_containerd_to_home.sh
set -euo pipefail

OLD="/var/lib/containerd"
NEW="/home/clj/docker-data/containerd"

echo "=== 1. 停止 Docker ==="
systemctl stop docker.socket 2>/dev/null || true
systemctl stop docker 2>/dev/null || true
sleep 2

echo "=== 2. 迁移 containerd 数据 ==="
if [ -d "${OLD}" ] && [ "$(ls -A "${OLD}" 2>/dev/null)" ]; then
    mkdir -p "$(dirname "${NEW}")"
    rsync -aP "${OLD}/" "${NEW}/"
    echo "同步完成"
    echo "=== 3. 备份并替换为 symlink ==="
    mv "${OLD}" "${OLD}.bak.$(date +%Y%m%d%H%M%S)"
else
    echo "旧目录为空，直接创建 symlink"
    rm -rf "${OLD}" 2>/dev/null || true
fi

mkdir -p "$(dirname "${OLD}")"
ln -s "${NEW}" "${OLD}"
echo "Symlink 已创建: ${OLD} -> ${NEW}"

echo "=== 4. 重启 Docker ==="
systemctl start docker
sleep 3

echo "=== 5. 验证 ==="
docker info 2>/dev/null | grep "Docker Root Dir"
ls -la /var/lib/containerd
df -h / /home | grep -E "^/dev"

echo "=== 完成 ==="
