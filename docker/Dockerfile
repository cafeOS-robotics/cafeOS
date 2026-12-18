FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends git python3-vcstool python3-colcon-common-extensions python3-rosdep && rm -rf /var/lib/apt/lists/*
WORKDIR /workspace
CMD ["bash"]
