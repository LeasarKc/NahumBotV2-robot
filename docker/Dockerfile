FROM ros:lyrical-ros-core

ARG ROS_DISTRO=lyrical
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=${ROS_DISTRO}

# Herramientas de compilación, librerías base y acceso a hardware de Raspberry Pi 5
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    i2c-tools \
    python3-colcon-common-extensions \
    python3-lgpio \
    python3-opencv \
    python3-pip \
    python3-rosdep \
    python3-serial \
    python3-smbus \
    ros-${ROS_DISTRO}-compressed-image-transport \
    ros-${ROS_DISTRO}-cv-bridge \
    ros-${ROS_DISTRO}-image-transport \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-rosidl-default-generators \
    ros-${ROS_DISTRO}-rosidl-default-runtime \
    ros-${ROS_DISTRO}-tf2-ros \
    ros-${ROS_DISTRO}-tf2-tools \
    ros-${ROS_DISTRO}-twist-mux \
    ros-${ROS_DISTRO}-xacro \
    && rm -rf /var/lib/apt/lists/*

# Dependencias Python usadas por los nodos y el puente FastAPI
RUN pip3 install --no-cache-dir --break-system-packages --ignore-installed \
    fastapi \
    geojson \
    pynmea2 \
    smbus2 \
    "uvicorn[standard]"

# Auto-cargar ROS 2 en sesiones interactivas de bash
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
    && echo "[ -f /workspace/ros2_ws/install/setup.bash ] && source /workspace/ros2_ws/install/setup.bash" >> /root/.bashrc

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /workspace/ros2_ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
