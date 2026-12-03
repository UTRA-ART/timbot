#!/bin/bash
# Container entrypoint: build the mounted checkout, display for Gazebo's sensors,
# Foxglove bridge, then the sim. Options (environment variables):
#   TIMBOT_CONFIG=<file>  launch config in launch/config/ (default sim.yaml, run headless)
#   TIMBOT_CV=1           simulated ZED camera + lane/depth detection (heavy without a GPU)
#   TIMBOT_RANSAC_RAMP_DETECTOR=0  use the legacy elevation-grid ramp detector instead
#   TIMBOT_RAMP_DETECTOR_USE_LIDAR=1  reserved; LiDAR input is not implemented yet
#   TIMBOT_RAMP_DETECTOR_USE_LANE_DETECTION=1  reserved; lane-restricted RANSAC is not implemented yet
#   TIMBOT_LOG_LEVEL=<l>  set every stage's log_level (debug|info|warn|error), e.g. to
#                         see node logs in Foxglove's Log panel (/rosout)
#   TIMBOT_WORLD=0        don't publish the Gazebo world's scenery (/gazebo_world*)
#   TIMBOT_GPU=1          render on the host GPU; needs the GPU passed in and the
#                         host's X display (DISPLAY + /tmp/.X11-unix) mounted. Linux only.
#   TIMBOT_GPU=wsl        render on the Windows GPU (Docker Desktop on WSL2) through Mesa's
#                         d3d12 driver; needs /dev/dxg and /usr/lib/wsl mounted
#                         (docker/compose.wsl-gpu.yaml). TIMBOT_GPU_NAME picks the adapter.
set -e
source /opt/ros/humble/setup.bash

if [ ! -f /ws/src/timbot/launch/package.xml ]; then
    echo "Mount the timbot repo at /ws/src/timbot (run it with docker compose up dev)." >&2
    exit 1
fi
cd /ws
colcon build --symlink-install --packages-skip zed_open_source \
    --event-handlers console_cohesion- status- summary+
source /ws/install/setup.bash

# Runtime copy of the config with the overrides applied (launch accepts an absolute path).
share=$(ros2 pkg prefix timbot_launch)/share/timbot_launch/config
CONFIG=/tmp/run_config.yaml
cp "$share/${TIMBOT_CONFIG:-sim.yaml}" "$CONFIG"
# Headless: Gazebo server only (sensors still render offscreen), and Foxglove instead of RViz.
sed -i -e "s/^  gui: true/  gui: false/" -e "/^rviz:/,/^[^ ]/ s/^  enabled: true/  enabled: false/" "$CONFIG"
[ "${TIMBOT_CV:-0}" = 1 ] && sed -i "s/^cv_enabled: false/cv_enabled: true/" "$CONFIG"
for setting in \
    "use_ransac_ramp_detector:${TIMBOT_RANSAC_RAMP_DETECTOR:-1}" \
    "ramp_detector_use_lidar:${TIMBOT_RAMP_DETECTOR_USE_LIDAR:-0}" \
    "ramp_detector_use_lane_detection:${TIMBOT_RAMP_DETECTOR_USE_LANE_DETECTION:-0}"; do
    key=${setting%%:*}
    value=${setting#*:}
    case "$value" in
        1|true|TRUE) value=true ;;
        0|false|FALSE) value=false ;;
        *) echo "Invalid boolean for ${key}: '${value}' (use 1/0 or true/false)." >&2; exit 1 ;;
    esac
    sed -i -E "s/^  ${key}:.*/  ${key}: ${value}/" "$CONFIG"
done
if [ -n "${TIMBOT_LOG_LEVEL:-}" ]; then
    case "$TIMBOT_LOG_LEVEL" in
        debug|info|warn|error) ;;
        *) echo "TIMBOT_LOG_LEVEL must be debug, info, warn or error (got '$TIMBOT_LOG_LEVEL')." >&2; exit 1 ;;
    esac
    sed -i -E "s/^(\s+log_level:\s*)[a-z]+/\1$TIMBOT_LOG_LEVEL/" "$CONFIG"
fi

if [ "${TIMBOT_GPU:-0}" = 1 ]; then
    ldconfig  # pick up the NVIDIA libraries mounted in by the container runtime
    sed -i "s/software_rendering: '1'/software_rendering: '0'/" "$CONFIG"
else
    # Gazebo's sensors need an OpenGL context even with no GUI.
    # A restarted container keeps the last run's lock; its PID may now be
    # another process, which makes Xvfb refuse to start.
    rm -f /tmp/.X99-lock /tmp/.X11-unix/X99
    Xvfb :99 -screen 0 1280x1024x24 -nolisten tcp &
    export DISPLAY=:99
    # Without the camera the sensors use ogre, whose gpu_lidar rays all read range_min on
    # the d3d12 driver; that sim runs at full speed on the CPU anyway, so only CV uses the GPU.
    if [ "${TIMBOT_GPU:-0}" = wsl ] && ! grep -q "^cv_enabled: true" "$CONFIG"; then
        echo "TIMBOT_GPU=wsl: CV is off, so rendering on the CPU (the GPU only helps TIMBOT_CV=1)." >&2
        export LIBGL_ALWAYS_SOFTWARE=1
    elif [ "${TIMBOT_GPU:-0}" = wsl ]; then
        if [ ! -e /dev/dxg ] || [ ! -e /usr/lib/wsl/lib/libd3d12.so ]; then
            echo "TIMBOT_GPU=wsl needs /dev/dxg and /usr/lib/wsl (docker/compose.wsl-gpu.yaml, Docker Desktop on WSL2)." >&2
            exit 1
        fi
        # Mesa's d3d12 driver draws on the Windows GPU through WSL's D3D12 libraries,
        # still via Xvfb. Without an adapter name it may pick an integrated GPU.
        # Ogre (ogre2) aborts in TextureGpu::copyTo without GL_ARB_copy_image; d3d12 only
        # lacks it for compressed<->plain copies (it has GL_NV_copy_image), which Ogre doesn't do.
        export LD_LIBRARY_PATH=/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH} \
            GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME="${TIMBOT_GPU_NAME:-NVIDIA}" \
            MESA_EXTENSION_OVERRIDE=+GL_ARB_copy_image
        sed -i "s/software_rendering: '1'/software_rendering: '0'/" "$CONFIG"
    else
        export LIBGL_ALWAYS_SOFTWARE=1
    fi
fi

# use_sim_time: Foxglove then stamps the goals it publishes with sim time, not the
# wall clock (Nav2 can't plan for a goal stamped decades in the sim's future).
ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=0.0.0.0 port:=8765 use_sim_time:=true &
# Foxglove's 3D panel publishes poses to /move_base_simple/goal unless its layout
# says otherwise; Nav2 only listens on /goal_pose.
ros2 run topic_tools relay /move_base_simple/goal /goal_pose &
# Costmaps raised a few cm as /foxglove/*_costmap: drawn in the same plane as /map, they flicker.
for c in global:0.02 local:0.04; do
    ros2 run topic_tools transform "/${c%%:*}_costmap/costmap" "/foxglove/${c%%:*}_costmap" \
        nav_msgs/msg/OccupancyGrid "setattr(m.info.origin.position, 'z', ${c##*:}) or m" --import nav_msgs \
        --wait-for-start --qos-reliability reliable --qos-durability transient_local --qos-depth 1 &
done

# The Gazebo world's scenery as markers on /gazebo_world (Foxglove can't show Gazebo itself).
world_args=$(python3 - "$CONFIG" "${TIMBOT_WORLD:-1}" <<'EOF'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1]))
g, s = c.get('gazebo') or {}, c.get('spawn') or {}
if g.get('enabled') and s.get('enabled') and sys.argv[2] != '0':
    print(f"-p world_file:={g.get('world_file', 'track.world')} -p spawn_x:={s.get('x', 0)}"
          f" -p spawn_y:={s.get('y', 0)} -p spawn_yaw:={s.get('yaw', 0)}"
          " -p true_pose_topic:=/gazebo/_true_poses")
EOF
)
if [ -n "$world_args" ]; then
    ros2 run gazebo_worlds world_markers.py --ros-args $world_args &
    # Gazebo's true model poses (all our worlds are named "default"), for the ground-truth ghost.
    # "_" hides the topic from Foxglove, which would otherwise subscribe to every TF-type topic.
    ros2 run ros_gz_bridge parameter_bridge \
        '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V' \
        --ros-args -p lazy:=true -r /world/default/dynamic_pose/info:=/gazebo/_true_poses &
fi

exec ros2 launch timbot_launch timbot.launch.py config:="$CONFIG" "$@"
