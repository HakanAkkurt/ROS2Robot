# Base: ROS2 Jazzy
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DOMAIN_ID=20
ENV ROS_DISTRO=jazzy

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-dev \
    python3-colcon-common-extensions \
    python3-psutil \
    python3-pil \
    python3-opencv \
    python3-numpy \
    libserial-dev \
    libpcl-dev \
    cmake \
    g++ \
    git \
    wget \
    i2c-tools \
    alsa-utils \
    'ros-jazzy-image-transport*' \
    ros-jazzy-image-geometry \
    ros-jazzy-pcl-conversions \
    ros-jazzy-pcl-ros \
    ros-jazzy-point-cloud-transport \
    ros-jazzy-point-cloud-transport-plugins \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-xacro \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joy \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-common \
    ros-jazzy-nav2-bringup \
    ros-jazzy-twist-mux \
    ros-jazzy-slam-toolbox \
    ros-jazzy-tf2-ros \
    ros-jazzy-tf2-tools \
    ros-jazzy-rosbridge-suite \
    ros-jazzy-nmea-navsat-driver \
    && rm -rf /var/lib/apt/lists/*

# HAILO AI HAT INTEGRATION (SAFE EXTRACTION)
COPY hailort_4.23.0_arm64.deb /tmp/
COPY hailort-4.23.0-cp312-cp312-linux_aarch64.whl /tmp/

RUN mkdir -p /tmp/hailo_extracted && \
    dpkg-deb -x /tmp/hailort_4.23.0_arm64.deb /tmp/hailo_extracted && \
    cp -r /tmp/hailo_extracted/usr/* /usr/ && \
    cp -r /tmp/hailo_extracted/lib/* /lib/ || true && \
    python3 -m pip install /tmp/hailort-4.23.0-cp312-cp312-linux_aarch64.whl --break-system-packages

# YDLIDAR, BOARD & REMAINING TOOLS
COPY ydlidar/YDLidar-SDK /tmp/YDLidar-SDK
RUN cd /tmp/YDLidar-SDK && \
    rm -rf build && \
    mkdir -p build && \
    cd build && \
    cmake .. && \
    make -j2 && \
    make install

COPY ROS-Driver-Board /tmp/ROS-Driver-Board
RUN cd /tmp/ROS-Driver-Board && python3 setup.py install

RUN python3 -m pip install --no-cache-dir luma.oled luma.core psutil pyserial --break-system-packages

RUN usermod -a -G dialout root && usermod -a -G i2c root

# Config for the Depth Camera Yahboom NUWA-HP60C
RUN echo "/ros2_ws/src/bumperbot_project/ascamera/libs/lib/aarch64-linux-gnu" > /etc/ld.so.conf.d/angstrong.conf && \
    ldconfig

WORKDIR /ros2_ws

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> /root/.bashrc
