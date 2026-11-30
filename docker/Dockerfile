# Dependencies for the headless Timbot sim: ROS 2, Gazebo (server only), Nav2,
# Cartographer, foxglove_bridge. No GPU or display needed; view it with Foxglove.
# Runs on linux/amd64 and linux/arm64 (Apple Silicon). See docker/README.md.
#
# Dependencies only: compose.yaml mounts the repo at /ws/src/timbot and start_sim.sh
# builds it at startup, so code changes never need an image rebuild. CI publishes this
# image (ghcr.io/utra-art/timbot-sim); rebuild locally only after changing this file
# or a package.xml:  docker compose build

# ---- package.xml files only, so dependency layers are only rebuilt when they change.
FROM docker.io/library/ros:humble-ros-base-jammy AS manifests
COPY . /src
RUN mkdir /manifests && cd /src \
    && find . -name package.xml -not -path "*/build/*" -not -path "*/install/*" \
       -exec cp --parents {} /manifests \;

# ---- Everything the workspace needs to build and run, but not the workspace itself.
FROM docker.io/library/ros:humble-ros-base-jammy AS deps
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1

# ROS / Gazebo packages the launch files use that rosdep doesn't pick up,
# plus Xvfb + Mesa so Gazebo's sensors can render offscreen on the CPU.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-gz \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-robot-localization \
        ros-humble-cartographer-ros \
        ros-humble-xacro \
        ros-humble-foxglove-bridge \
        ros-humble-topic-tools \
        ros-humble-rmw-cyclonedds-cpp \
        python3-pip python3-scipy \
        xvfb libgl1-mesa-dri \
        git \
    && rm -rf /var/lib/apt/lists/*

# With the default Fast DDS, Nav2's lifecycle_manager intermittently loses a service
# reply during bringup and Nav2 never activates (~1 start in 4 here). Cyclone avoids it.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# utm: GPS conversion in load_waypoints. torch is left out: the classical lane
# detector (the sim default) doesn't need it, and it would triple the image size.
RUN pip3 install --no-cache-dir utm

# The one Gazebo model track.world loads.
RUN git clone --depth 1 --filter=blob:none --sparse https://github.com/osrf/gazebo_models.git /tmp/gm \
    && git -C /tmp/gm sparse-checkout set construction_barrel \
    && mkdir -p /root/.gazebo/models \
    && mv /tmp/gm/construction_barrel /root/.gazebo/models/ \
    && rm -rf /tmp/gm

COPY --from=manifests /manifests /ws/src/timbot
RUN apt-get update \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths /ws/src --ignore-src -r -y \
    && rm -rf /var/lib/apt/lists/* /ws/src

WORKDIR /ws
COPY docker/start_sim.sh /start_sim.sh
# Bigger DDS receive buffer so CV point clouds aren't dropped (details in the file).
COPY docker/cyclonedds.xml /etc/cyclonedds.xml
ENV CYCLONEDDS_URI=file:///etc/cyclonedds.xml
EXPOSE 8765
ENTRYPOINT ["/start_sim.sh"]
