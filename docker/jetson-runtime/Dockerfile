# Jetson Orin Nano / JetPack 6 runtime.
#
# The deployed robot reports Ubuntu 22.04 arm64 and L4T R36.5. NVIDIA does not
# publish every point-release base tag, so the base remains configurable and
# defaults to the compatible JetPack 6 R36.4 line. Validate the selected tag
# against the target's installed JetPack before deployment.
ARG L4T_BASE_IMAGE=nvcr.io/nvidia/l4t-base:r36.4.0

FROM ${L4T_BASE_IMAGE} AS ros-base

ARG DEBIAN_FRONTEND=noninteractive
ARG ROS_DISTRO=humble

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        gnupg \
        locales \
        lsb-release \
    && locale-gen en_US en_US.UTF-8 \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://packages.ros.org/ros2/ubuntu jammy main" \
        > /etc/apt/sources.list.d/ros2.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        bluez \
        curl \
        iproute2 \
        libgl1 \
        libglib2.0-0 \
        procps \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
        python3-spidev \
        ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-geometry-msgs \
        ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-rclpy \
        ros-${ROS_DISTRO}-realsense2-camera \
        ros-${ROS_DISTRO}-ros-base \
        ros-${ROS_DISTRO}-rosbag2-py \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
        ros-${ROS_DISTRO}-sensor-msgs \
        ros-${ROS_DISTRO}-std-msgs \
        ros-${ROS_DISTRO}-std-srvs \
        ros-${ROS_DISTRO}-tf2-ros \
        tini \
        upower \
        util-linux \
    && rm -rf /var/lib/apt/lists/*

ENV LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    ROS_DISTRO=${ROS_DISTRO}


FROM ros-base AS builder

WORKDIR /workspace
COPY src/ /workspace/src/
COPY docker/jetson-runtime/requirements.txt /tmp/requirements.txt

RUN python3 -m pip install --no-cache-dir -r /tmp/requirements.txt
RUN rosdep init 2>/dev/null || true
RUN rosdep update \
    && source /opt/ros/${ROS_DISTRO}/setup.bash \
    && rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -y \
    && colcon build \
        --base-paths src \
        --merge-install \
        --install-base /opt/horseshitbot \
        --cmake-args -DCMAKE_BUILD_TYPE=Release


FROM ros-base AS runtime

ARG APP_UID=1000
ARG APP_GID=1000
ARG VCS_REF=unknown
ARG BUILD_DATE=unknown

LABEL org.opencontainers.image.title="HorseShitBot Jetson ROS 2 runtime" \
      org.opencontainers.image.description="Hardware-gated Jetson runtime; validation mode is the default" \
      org.opencontainers.image.revision="${VCS_REF}" \
      org.opencontainers.image.created="${BUILD_DATE}" \
      org.opencontainers.image.source="https://github.com/AlexisWiasmitinow/HorseShitBot"

COPY docker/jetson-runtime/requirements.txt /tmp/requirements.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/requirements.txt \
    && groupadd --gid "${APP_GID}" hsb \
    && useradd --uid "${APP_UID}" --gid "${APP_GID}" \
        --create-home --home-dir /home/hsb --shell /bin/bash hsb \
    && mkdir -p \
        /config \
        /data/calibration \
        /home/hsb/.config/horseshitbot \
        /home/hsb/log \
        /home/hsb/models \
        /home/hsb/rosbags \
        /run/horseshitbot \
    && chown -R hsb:hsb /config /data /home/hsb /run/horseshitbot \
    && rm -f /tmp/requirements.txt

COPY --from=builder /opt/horseshitbot /opt/horseshitbot
COPY docker/jetson-runtime/entrypoint.sh /usr/local/bin/hsb-container-entrypoint
COPY docker/jetson-runtime/healthcheck.sh /usr/local/bin/hsb-container-healthcheck
COPY docker/jetson-runtime/smoke-test.sh /usr/local/bin/hsb-container-smoke-test

RUN chmod 0755 \
        /usr/local/bin/hsb-container-entrypoint \
        /usr/local/bin/hsb-container-healthcheck \
        /usr/local/bin/hsb-container-smoke-test

ENV HOME=/home/hsb \
    ROBOT_MODE=validate \
    ROS_DOMAIN_ID=42 \
    ROS_LOCALHOST_ONLY=1 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROBOT_PARAMS_FILE=/config/params.yaml \
    ENABLE_CAMERA=true \
    ENABLE_MKS=true \
    ENABLE_LIDAR=true \
    ENABLE_BATTERY=true \
    ENABLE_IMU=true \
    ALLOW_HARDWARE_RUNTIME=no

USER hsb
WORKDIR /home/hsb

HEALTHCHECK --interval=10s --timeout=4s --start-period=45s --retries=3 \
    CMD ["/usr/local/bin/hsb-container-healthcheck"]

ENTRYPOINT ["/usr/bin/tini", "--", "/usr/local/bin/hsb-container-entrypoint"]


FROM runtime AS test

USER root
COPY src/ /workspace/src/
COPY scripts/ /workspace/scripts/
COPY test/ /workspace/test/
RUN chown -R hsb:hsb /workspace
USER hsb
WORKDIR /workspace
ENV ROBOT_MODE=test
