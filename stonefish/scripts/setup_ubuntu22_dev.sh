#!/usr/bin/env bash
set -euo pipefail

if [[ "$(lsb_release -cs)" != "jammy" ]]; then
    echo "[WARN] This script is intended for Ubuntu 22.04 jammy."
fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

sudo apt-get update
sudo apt-get install -y \
    build-essential \
    cmake \
    curl \
    git \
    gnupg \
    lsb-release \
    libfreetype6-dev \
    libgl1-mesa-dev \
    libglm-dev \
    libglu1-mesa-dev \
    libomp-dev \
    libsdl2-dev \
    mesa-utils \
    ninja-build \
    pkg-config \
    python3-pip \
    software-properties-common

if [[ ! -f /etc/apt/sources.list.d/ros2.list ]]; then
    sudo add-apt-repository universe -y
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
fi

sudo apt-get update
sudo apt-get install -y \
    ros-humble-ament-cmake \
    ros-humble-ros-base \
    ros-humble-geometry-msgs \
    ros-humble-rosidl-typesupport-cpp \
    ros-humble-std-msgs

python3 -m pip install --user -r "${ROOT_DIR}/requirements.txt"

echo
echo "[OK] Base development dependencies are installed."
echo "Run: source /opt/ros/humble/setup.bash"
echo "Then: scripts/build_tests.sh"
