# Timbot sim in Docker + Foxglove

Runs the full sim (Gazebo, Nav2, and optionally the EKFs and Cartographer) headless in a container on
Windows, macOS or Linux, and shows it in Foxglove instead of RViz/Gazebo windows.
No ROS install or GPU needed on your machine.

## Setup (once)
1. Install [Docker Desktop](https://www.docker.com/products/docker-desktop/)
   (Linux: Docker Engine + the compose plugin also works).
2. Docker Desktop → Settings → Resources: give it **at least 4 GB memory and 4 CPUs**.
3. **Windows only**, before cloning: `git config --global core.autocrlf input`.
   Git for Windows otherwise checks scripts out with CRLF line endings, which break
   them inside the Linux container (the repo's `.gitattributes` can't cover the
   submodules). Or clone from a WSL (Ubuntu) shell instead and run `docker compose`
   there; both work and the dev build speed is similar.
4. Clone the repo with submodules:
   `git clone --recurse-submodules https://github.com/UTRA-ART/timbot.git`
5. Get access to the UTRA ART workspace on [Foxglove](https://app.foxglove.dev).

## Run the sim
From the repo root:
```bash
docker compose up dev
```
This pulls the dependency image (`ghcr.io/utra-art/timbot-sim`, built from `main` by CI),
mounts your checkout into it, runs `colcon build` and starts the sim. Stop it with `Ctrl+C`.
After editing code, just stop and rerun it (a few seconds when little changed).

Then open Foxglove → **Connect to a robot** → **Foxglove WebSocket** → `ws://localhost:8765`,
or go straight to
`https://app.foxglove.dev/utra-art/view?ds=foxglove-websocket&ds.url=ws%3A%2F%2Flocalhost%3A8765`.
A starter layout is in `docker/foxglove_layout.json` (layout menu → **Import from file**).

- The first run builds the workspace from scratch (a few minutes); later runs only rebuild what changed.
- Get the latest image after `main`'s Dockerfile or a `package.xml` changes: `docker compose pull`.
- Changed the Dockerfile or a `package.xml` yourself? Build the image locally: `docker compose build`.
  If the image can't be pulled (offline, or not published yet), `docker compose up dev` builds it
  locally too (10–20 min, once).
- Build output lives in Docker volumes, not your checkout. If the build gets into
  a bad state: `docker compose down -v`.
- Shell inside the running sim: `docker compose exec dev bash`, then
  `source /ws/install/setup.bash` and use `ros2 topic list` etc. as usual.

## Options
Set before the command, e.g. `TIMBOT_CV=1 docker compose up dev`
(PowerShell: `$env:TIMBOT_CV=1; docker compose up dev`).

| Variable | Effect |
|---|---|
| `TIMBOT_CV=1` | Simulated ZED camera + lane/depth detection (`/zed_node/left/image`, `/cv/model_output`). Best with the GPU setup below. On the CPU it still works, but the camera runs at ~4–6 Hz and the sim runs below real time (real-time factor ~0.4–0.6). |
| `TIMBOT_LOG_LEVEL=info` | Sets every node's log level (`debug`, `info`, `warn`, `error`). The configs default most nodes to `error`; use `info` to see node logs in a Foxglove **Log** panel on `/rosout`. Launch and Gazebo output only appear in `docker compose logs -f`. |
| `TIMBOT_LOCALIZATION=slam` | Where the robot's pose comes from (overrides `localization` in the config). Default `ground_truth`: Gazebo's true pose, to test planning and control without localization error. `odometry`: wheel odometry + IMU only (drifts over a lap). `slam`: EKFs + Cartographer, as on the rover; the only mode with a `/map`. |
| `TIMBOT_WORLD=0` | Don't publish the ground-truth topics at all (`/gazebo_world*`); saves a little CPU in the container. |
| `TIMBOT_CONFIG=<file>` | Launch config from `launch/config/` (default `sim.yaml`; always run headless: no Gazebo GUI or RViz). |
| `TIMBOT_TAG=<tag>` | Which published image `docker compose up dev` pulls (default `latest`, built from `main`). |

## Using it in Foxglove
- **Send a nav goal:** in the 3D panel, right-click the publish button (⊕, right-hand
  toolbar) → *Pose*, then click it and click-drag on the map (click = position,
  drag = heading). Like RViz's 2D Goal Pose. Works with Foxglove's default pose topic
  (`/move_base_simple/goal`, relayed in the container) or `/goal_pose`.
- **After restarting the sim, reload the Foxglove tab.** Foxglove follows the sim's
  clock, which restarts at 0, so plots otherwise stay stuck on the previous run.
- **Plots** need a numeric field, e.g. `/cmd_vel.linear.x`, not just `/cmd_vel`.
- **Drive manually:** a Teleop panel publishing to `/joy_vel`. twist_mux starts in
  "manual" mode (`joy_priority` = true, as on the rover until the controller's toggle
  button is pressed), so only joystick-priority input gets through; `/key_vel` is
  ignored until that's toggled. Nav2 publishes to `/cmd_vel` directly, so nav goals
  work either way.
- **Robot model:** `/robot_lowpoly` is a lightweight copy of the robot (about 25k
  triangles instead of 1M; regenerate with `description/rover_model/meshes/lowpoly/make_lowpoly.py`).
  The full-detail `/robot_description` is hidden by default; it's a 40 MB download.
- **Ground truth (opt-in):** hidden by default, since they can lag weaker computers.
  Tick them in the 3D panel's Topics list; hidden topics aren't downloaded at all.
  - `/gazebo_world`: walls, ramps and barrels, placed from the robot's spawn pose.
  - `/gazebo_world/ground`: the textured pavement (the heaviest; 3 MB texture).
  - `/gazebo_world/ground_truth`: a green ghost of the robot at its true pose in Gazebo.

  Where the ghost and the grey robot separate, or the lidar/map is offset from the
  walls, the localization estimate is off by that much.
- **GPS waypoints:** two layers, both shown by the starter layout.
  - `/gazebo_world/waypoints`: green discs with poles, where the waypoints of the config's
    `load_waypoints.config_file` truly are in the world (drawn even with `load_waypoints` off).
  - `/waypoints`: spheres where the robot thinks they are: the goals it sends to Nav2, after the
    GPS `utm -> map` transform. Orange = current goal, grey = reached, blue = still to come;
    the line joins them in visiting order.

  If the spheres sit off the discs, that's the GPS/datum/heading error (about 0.1 m in the sim).
  `sim.yaml` runs `load_waypoints`, so the robot sets off for waypoint 1 on its own; sending
  a nav goal from Foxglove stops the waypoint run.
- **Camera:** an Image panel on `/zed_node/left/image` (needs `TIMBOT_CV=1`).

## Linux + NVIDIA GPU (optional)
Not needed for the default sim, which runs at full speed on the CPU. The GPU
halves Gazebo's CPU use and makes `TIMBOT_CV=1` cheap. Install the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), then:
```bash
xhost +SI:localuser:root    # once per login: let the container use your X display
docker compose -f compose.yaml -f docker/compose.gpu.yaml up dev
```
No window opens; Gazebo just uses your display's GPU to render its sensors.

## Windows GPU for CV (optional)
With Docker Desktop's WSL2 backend, `TIMBOT_CV=1` can render on your Windows GPU
(through Mesa's D3D12 driver): the camera then runs at its full 10 Hz and the sim
in real time, instead of ~5 Hz and ~0.5×. Run it from a **WSL shell** (it mounts
WSL's `/usr/lib/wsl`), with Docker Desktop → Settings → Resources → WSL integration
on for that distro:
```bash
TIMBOT_CV=1 docker compose -f compose.yaml -f docker/compose.wsl-gpu.yaml up dev
```
Picks the NVIDIA GPU by default; on another GPU set `TIMBOT_GPU_NAME` to part of its
name (e.g. `TIMBOT_GPU_NAME=AMD`). Without `TIMBOT_CV=1` it renders on the CPU as usual:
the non-CV sim doesn't need the GPU, and its lidar reads wrong on this driver.

## Troubleshooting
- **`failed to connect to the docker API` (`npipe://` or `docker.sock`):** Docker
  Desktop isn't running. Start it, wait until the engine is running, and retry (in a
  WSL shell, run `hash -r` first). Settings → General → *Start Docker Desktop when you
  sign in* avoids this.
- **`exec /start_sim.sh: no such file or directory`, or colcon fails with
  `Syntax error: end of file unexpected` (Windows):** the clone has CRLF line
  endings. Run `git config --global core.autocrlf input`, delete the clone, clone it
  again, then `docker compose down -v` and `docker compose build`.
- **Foxglove can't connect / sim has no sensor data, with a VPN on:** Cisco Secure
  Client (AnyConnect) blocks traffic to Docker's networks while connected. Disconnect
  it, or enable *Allow local (LAN) access* in its preferences if your profile allows.
- **With `TIMBOT_CV=1` on Linux, obstacle points are missing or Nav2 never activates:** the
  camera's point clouds need a 4 MB network receive buffer (`docker/cyclonedds.xml`), and
  Linux caps it at `net.core.rmem_max` (often ~208 KB). Check with `sysctl net.core.rmem_max`;
  raise it with `sudo sysctl -w net.core.rmem_max=4194304`.

## Limits
- Simulation only. The real rover (`comp.yaml`, serial/USB devices, the Pi link) stays on the native install.
- CV uses the classical lane detector; torch/YOLO isn't in the image.
- The Gazebo GUI and RViz don't run here; Foxglove replaces both.

## Maintainers: the published image
`.github/workflows/docker.yml` builds the Dockerfile (dependencies only, no source) for
amd64 and arm64 on native runners and pushes `ghcr.io/utra-art/timbot-sim`:
`:latest` and `:main` on pushes to `main`, `:<tag>` for `v*` tags, and `:<branch>` for
manual runs (Actions → Docker image → Run workflow). Pull requests that touch the
Docker files or any `package.xml` are built but not pushed.

After the first publish, make the package public (GitHub → UTRA-ART → Packages →
timbot-sim → Package settings → Change visibility), or members will need
`docker login ghcr.io` to pull it.
