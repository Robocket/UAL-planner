ARG ROS_IMAGE=ros:jazzy-ros-base
FROM ${ROS_IMAGE} AS ground
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends \
      gosu iproute2 python3-pip python3-venv python3-numpy \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv --system-site-packages /opt/ual-web \
    && /opt/ual-web/bin/python -m pip install --no-cache-dir aiohttp==3.11.18
ENV HOME=/home/ual UAL_PYTHON=/opt/ual-web/bin/python
WORKDIR /workspace/UAL-planner
COPY docker/entrypoint.sh /usr/local/bin/ual-entrypoint
ENTRYPOINT ["/usr/local/bin/ual-entrypoint"]
CMD ["bash"]

FROM ground AS planner
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git pkg-config pybind11-dev python3-dev \
      libeigen3-dev libopencv-dev libcurl4-openssl-dev libssl-dev \
      python3-opencv python3-yaml python3-pytest \
      ros-jazzy-ament-cmake-python ros-jazzy-ament-cmake-gtest \
      ros-jazzy-ament-cmake-pytest ros-jazzy-cv-bridge \
      ros-jazzy-diagnostic-msgs ros-jazzy-nav-msgs ros-jazzy-trajectory-msgs \
      ros-jazzy-sensor-msgs-py ros-jazzy-visualization-msgs \
      ros-jazzy-tf2-ros ros-jazzy-rosidl-default-generators \
      ros-jazzy-rosidl-default-runtime ros-jazzy-launch-ros ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

FROM planner AS sim
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-gz-tools-vendor \
      libasio-dev libtinyxml2-dev libspdlog-dev libxml2-utils \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
      python3-empy python3-jinja2 python3-packaging python3-jsonschema \
      python3-setuptools python3-wheel unzip zip rsync bc \
    && rm -rf /var/lib/apt/lists/*
# Warm the package cache in the image. setup_px4_sim.sh creates the actual venv
# in the persistent sim volume, using the same pinned requirements as native use.
COPY scripts/requirements_px4_sim.txt /opt/ual/requirements_px4_sim.txt
RUN python3 -m pip download --dest /opt/ual/wheels -r /opt/ual/requirements_px4_sim.txt
ENV PIP_FIND_LINKS=/opt/ual/wheels
