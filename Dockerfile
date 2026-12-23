# HaptiLink (IROS 2026) - headless replication image.
#
# Ubuntu 22.04 / ROS 2 Humble with the system Python, OpenCV 4.5 (cv2.aruco),
# cv_bridge/message_filters/tf2 and the arm-none-eabi toolchain for the
# STM32F103C8 glove firmware. RealSense, RTAB-Map and RViz are not installed:
# the demo replaces the camera and the glove with synthetic, ground-truth data.
#
# Build:
#   docker build -t osrr/lisushang87__haptilink:demo .
# Run the demo (CPU only, about one minute):
#   docker run --rm -e ROS_DOMAIN_ID=65 osrr/lisushang87__haptilink:demo
# On hosts whose default Docker runtime is nvidia add -e NVIDIA_VISIBLE_DEVICES=void.
# The demo prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL"; outputs go to
# $DEMO_OUT (default: a fresh temporary directory).
FROM ros:humble-ros-base-jammy

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    MAKEFLAGS=-j${MAKE_JOBS}

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-opencv python3-numpy python3-scipy python3-yaml python3-serial \
        ros-humble-cv-bridge ros-humble-message-filters ros-humble-tf2-ros \
        ros-humble-tf2-geometry-msgs ros-humble-visualization-msgs \
        gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev \
        make gcc libc6-dev \
    && rm -rf /var/lib/apt/lists/*

RUN useradd --create-home --uid 1000 haptilink
COPY --chown=haptilink:haptilink . /opt/haptilink
WORKDIR /opt/haptilink
RUN chmod +x docker/demo/run_demo.sh

USER haptilink
CMD ["/opt/haptilink/docker/demo/run_demo.sh"]
