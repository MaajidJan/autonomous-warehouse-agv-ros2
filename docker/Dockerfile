# ==============================================================================
# Autonomous Warehouse AGV MVP - Phase 1 Development Container
# Target: ROS 2 Humble Hawksbill on Ubuntu 22.04 LTS with GPU & WSLg GUI Passthrough
# ==============================================================================

FROM osrf/ros:humble-desktop-full

# Set non-interactive mode during build
ENV DEBIAN_FRONTEND=noninteractive
ENV SHELL=/bin/bash

# Configure apt for reliable IPv4 connections
RUN echo 'Acquire::ForceIPv4 "true";' > /etc/apt/apt.conf.d/99force-ipv4

# Update apt repositories and install essential system tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    bash-completion \
    build-essential \
    cmake \
    curl \
    git \
    gnupg2 \
    htop \
    iproute2 \
    iputils-ping \
    libcanberra-gtk-module \
    libcanberra-gtk3-module \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    mesa-utils \
    nano \
    net-tools \
    python3-colcon-common-extensions \
    python3-pip \
    python3-rosdep \
    python3-vcstool \
    sudo \
    tmux \
    tree \
    udev \
    usbutils \
    vim \
    wget \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

# Install Navigation, Localization, Control, and Simulation ROS 2 Packages
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-smac-planner \
    ros-humble-nav2-mppi-controller \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-diff-drive-controller \
    ros-humble-joint-state-broadcaster \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-tf-transformations \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-image-transport-plugins \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/* \
    && sed -i '1a #extension GL_ARB_shading_language_420pack : enable' /opt/ros/humble/share/rviz_rendering/ogre_media/materials/glsl120/indexed_8bit_image.frag \
    && sed -i 's/uniform sampler2D eight_bit_image;/layout(binding = 0) uniform sampler2D eight_bit_image;/' /opt/ros/humble/share/rviz_rendering/ogre_media/materials/glsl120/indexed_8bit_image.frag \
    && sed -i 's/uniform sampler1D palette;/layout(binding = 1) uniform sampler1D palette;/' /opt/ros/humble/share/rviz_rendering/ogre_media/materials/glsl120/indexed_8bit_image.frag

# Install AI, Computer Vision, and Kinematics Python libraries
# Using pre-compiled PyTorch wheels with CPU/CUDA compatibility
# Pin numpy<2 (numpy 1.26.4) to maintain ABI compatibility with ROS 2 Humble cv_bridge
RUN pip3 install --no-cache-dir \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu \
    && pip3 install --no-cache-dir \
    "numpy==1.26.4" \
    transforms3d \
    scipy \
    pyyaml \
    onnx \
    onnxruntime \
    && pip3 install --no-cache-dir --no-deps ultralytics \
    && pip3 install --no-cache-dir "numpy==1.26.4"

# Create non-root developer user 'agv' matching typical WSL host UID (1000)
ARG USERNAME=agv
ARG USER_UID=1000
ARG USER_GID=1000

RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME \
    && usermod -aG video,dialout,plugdev $USERNAME

# Set up ROS 2 environment sourcing and colorized prompt for bash
RUN echo "source /opt/ros/humble/setup.bash" >> /etc/bash.bashrc \
    && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /etc/bash.bashrc \
    && echo "export RCUTILS_COLORIZED_OUTPUT=1" >> /etc/bash.bashrc

# Setup entrypoint script
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# Setup working directory for the ROS 2 workspace
USER $USERNAME
WORKDIR /home/agv/agv_ws

# Setup user bashrc for local workspace sourcing & clean Gazebo / X11 GUI environment
RUN echo "if [ -f /home/agv/agv_ws/install/setup.bash ]; then source /home/agv/agv_ws/install/setup.bash; fi" >> ~/.bashrc \
    && echo "export GAZEBO_RESOURCE_PATH=/usr/share/gazebo-11:/home/agv/agv_ws/src/agv_sim" >> ~/.bashrc \
    && echo "export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/home/agv/agv_ws/src/agv_sim/models:/home/agv/agv_ws/src/aws-robomaker-small-warehouse-world/models" >> ~/.bashrc \
    && echo "export GAZEBO_MODEL_DATABASE_URI=''" >> ~/.bashrc \
    && echo "export XDG_RUNTIME_DIR=/tmp/runtime-agv && mkdir -p /tmp/runtime-agv && chmod 700 /tmp/runtime-agv 2>/dev/null || true" >> ~/.bashrc \
    && echo "export QT_QPA_PLATFORM=xcb" >> ~/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]
