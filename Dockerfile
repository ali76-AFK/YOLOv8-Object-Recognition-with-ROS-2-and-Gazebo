FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-vision-msgs \
      ros-jazzy-rqt-image-view \
      ros-jazzy-rviz2 \
      python3-pip python3-colcon-common-extensions \
      mesa-utils libgl1 libgl1-mesa-dri libegl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# CPU torch by default (small). For NVIDIA training build with:
#   docker compose build --build-arg TORCH_INDEX=https://download.pytorch.org/whl/cu124
ARG TORCH_INDEX=https://download.pytorch.org/whl/cpu
RUN pip3 install --no-cache-dir --break-system-packages "numpy<2" torch torchvision --index-url ${TORCH_INDEX} \
 && pip3 install --no-cache-dir --break-system-packages "numpy<2" ultralytics

WORKDIR /ws
COPY ros_ws/src /ws/src
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENV YOLO_CONFIG_DIR=/data/.ultralytics
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
