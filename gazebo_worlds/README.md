# Gazebo World Files

This directory contains Gazebo simulation world files and launch configurations.

## Purpose

Gazebo worlds define simulation environments for testing the robot in various scenarios.

## File Types

- `.world` files - Gazebo world definitions
- `.launch.py` files - Launch files for simulation
- `.sdf` files - Model definitions
- Configuration files for simulated sensors

## Environment Paths
set the gazebo environment path to: 
export GZ_SIM_RESOURCE_PATH=~/.gazebo/models:$GZ_SIM_RESOURCE_PATH
## Usage

Launch a simulation world:

```bash
ros2 launch gazebo_worlds load_igvc_full.launch.py
```

## File explanation
- `track.world`: Standard map, has walls so LIDAR marks lane lines 
- `track_cv.world`: Standard map, has no walls so CV marks lane lines
- `ramp_track.world`: Test with ramp in front of robot on spawn
- `empty.world`: Just the floor, with no obstacles

- `IGVC_pavement.png`: Modified map to widen areas which are clearly wrong
- `composite_preview.png`: The original IGVC rules map vs `IGVC_pavement.png`, for comparison

The original map and track are in git history: `git show 06e3c43:gazebo_worlds/worlds/IGVC_pavement.png > IGVC_pavement_old.png` (same for `track.world`).