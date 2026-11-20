FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

ARG UBUNTU_MIRROR=
RUN if [[ -n "${UBUNTU_MIRROR}" ]]; then \
        sed -i "s#http://archive.ubuntu.com/ubuntu#${UBUNTU_MIRROR}#g; s#http://security.ubuntu.com/ubuntu#${UBUNTU_MIRROR}#g" /etc/apt/sources.list; \
    fi \
    && apt-get update \
    && apt-get install -y --no-install-recommends -o Acquire::Retries=5 \
    build-essential \
    cmake \
    git \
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
    ros-humble-ament-cmake \
    ros-humble-geometry-msgs \
    ros-humble-rosidl-typesupport-cpp \
    ros-humble-std-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /tmp/stonefish-requirements.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/stonefish-requirements.txt

ARG USERNAME=clj
ARG USER_UID=1000
ARG USER_GID=1000
ARG INPUT_GID=107
RUN if ! getent group "${INPUT_GID}" >/dev/null; then \
        groupadd --gid "${INPUT_GID}" input; \
    fi \
    && if ! getent group "${USER_GID}" >/dev/null; then \
        groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi \
    && if ! getent passwd "${USER_UID}" >/dev/null; then \
        useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}"; \
    fi

COPY docker/entrypoint.sh /usr/local/bin/stonefish-entrypoint
RUN chmod +x /usr/local/bin/stonefish-entrypoint

WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/stonefish-entrypoint"]
CMD ["bash"]
