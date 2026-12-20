FROM ros:jazzy-ros-base
RUN apt-get -o Acquire::Retries=3 update && \
    apt-get install -y --no-install-recommends ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
      ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros-py \
      libgl1-mesa-dri libegl-mesa0 python3-pil && rm -rf /var/lib/apt/lists/*
ENV LIBGL_ALWAYS_SOFTWARE=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
WORKDIR /sim
RUN apt-get -o Acquire::Retries=3 update && \
    apt-get install -y --no-install-recommends ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
      python3-shapely fonts-dejavu-core && rm -rf /var/lib/apt/lists/*
# Jazzy nav2-bringup currently installs SLAM Toolbox. Check the runtime here.
RUN test -x /opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node
COPY sim/CMakeLists.txt sim/drive_guard.cpp ./
RUN . /opt/ros/jazzy/setup.sh && cmake -S . -B /tmp/build -DCMAKE_BUILD_TYPE=Release && \
    cmake --build /tmp/build && cp /tmp/build/drive_guard /usr/local/bin && rm -rf /tmp/build
COPY sim/ ./
CMD ["python3", "-u", "run.py", "--smoke"]
