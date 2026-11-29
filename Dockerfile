FROM ros:jazzy-ros-base-noble
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git python3-colcon-common-extensions python3-pytest \
    python3-opencv python3-numpy python3-scipy python3-matplotlib python3-yaml python3-pil \
    xauth xdotool x11-apps mesa-utils ffmpeg \
    ros-jazzy-ros-gz ros-jazzy-gz-sim-vendor ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-rqt-graph ros-jazzy-rqt-plot ros-jazzy-rqt-image-view \
    ros-jazzy-teleop-twist-keyboard ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox ros-jazzy-pointcloud-to-laserscan ros-jazzy-cv-bridge \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /work
CMD ["sleep", "infinity"]
