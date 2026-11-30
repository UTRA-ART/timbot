# Timbot sim in Docker + Foxglove

Runs the full sim (Gazebo, EKFs, Cartographer, Nav2) headless in a container on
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
docker compose up
```
This pulls the prebuilt image (`ghcr.io/utra-art/timbot-sim`, built from `main`
by CI) and starts the sim. Stop it with `Ctrl+C`. To get the latest image: `docker compose pull`.
If the image isn't published (yet), you'll see `error from registry: denied` (Docker
Desktop: `unauthorized`) and it
builds locally instead (about 5–20 min, once). That's expected.

Then open Foxglove → **Connect to a robot** → **Foxglove WebSocket** → `ws://localhost:8765`,
or go straight to
`https://app.foxglove.dev/utra-art/view?ds=foxglove-websocket&ds.url=ws%3A%2F%2Flocalhost%3A8765`.
A starter layout is in `docker/foxglove_layout.json` (layout menu → **Import from file**).

## Develop (run your own code)
```bash
docker compose up dev
```
Mounts your checkout into the container and runs `colcon build` on every start,
so after editing code just stop and rerun it (a few seconds when little changed).
The first run builds a local image (10–20 min, needs internet). After that it works offline.

- Build output lives in Docker volumes, not your checkout. If the build gets into
  a bad state: `docker compose down -v`.
- Changed a `package.xml` or the Dockerfile? Rebuild the image: `docker compose build dev`.
- Shell inside the running sim: `docker compose exec dev bash`, then
  `source /ws/install/setup.bash` and use `ros2 topic list` etc. as usual.

## Options
Set before the command, e.g. `TIMBOT_CV=1 docker compose up dev`
(PowerShell: `$env:TIMBOT_CV=1; docker compose up dev`).

| Variable | Effect |
|---|---|
| `TIMBOT_CV=1` | Simulated ZED camera + lane/depth detection (`/zed_node/left/image`, `/cv/model_output`). Best with the GPU setup below. On the CPU it still works, but the camera drops to ~3 Hz and the sim runs below real time (real-time factor ~0.6–0.9). |
| `TIMBOT_LOG_LEVEL=info` | Sets every node's log level (`debug`, `info`, `warn`, `error`). The configs default most nodes to `error`; use `info` to see node logs in a Foxglove **Log** panel on `/rosout`. Launch and Gazebo output only appear in `docker compose logs -f`. |
| `TIMBOT_WORLD=0` | Don't publish the ground-truth topics at all (`/gazebo_world*`); saves a little CPU in the container. |
| `TIMBOT_CONFIG=<file>` | Launch config from `launch/config/` (default `sim.yaml`; always run headless: no Gazebo GUI or RViz). |
| `TIMBOT_TAG=<tag>` | Which published image `docker compose up` pulls (default `latest`, built from `main`; `docker` = the `docker` branch). |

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
  - `/gazebo_world/ground`: the textured pavement (the heaviest; 8.6 MB texture).
  - `/gazebo_world/ground_truth`: a green ghost of the robot at its true pose in Gazebo.

  Where the ghost and the grey robot separate, or the lidar/map is offset from the
  walls, the localization estimate is off by that much.
- **Camera:** an Image panel on `/zed_node/left/image` (needs `TIMBOT_CV=1`).

## Gazebo window (Windows, optional)
Foxglove is the main view, but on Windows (WSL 2) you can also open Gazebo's own
window. Start the sim with the WSLg override, then open the window:
```bash
docker compose -f compose.yaml -f docker/compose.wslg.yaml up -d dev      # or: ... up -d (sim)
docker compose exec dev bash src/timbot/docker/gazebo_gui.sh             # or: exec sim ...
```
It renders on the CPU, so it can be sluggish. Closing it leaves the sim running.
Works from a WSL shell, PowerShell or Git Bash.

## Linux + NVIDIA GPU (optional)
Not needed for the default sim, which runs at full speed on the CPU. The GPU
halves Gazebo's CPU use and makes `TIMBOT_CV=1` cheap. Install the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), then:
```bash
xhost +SI:localuser:root    # once per login: let the container use your X display
docker compose -f compose.yaml -f docker/compose.gpu.yaml up        # or: ... up dev
```
No window opens; Gazebo just uses your display's GPU to render its sensors.

## Troubleshooting
- **`failed to connect to the docker API` (`npipe://` or `docker.sock`):** Docker
  Desktop isn't running. Start it, wait until the engine is running, and retry (in a
  WSL shell, run `hash -r` first). Settings → General → *Start Docker Desktop when you
  sign in* avoids this.
- **`exec /start_sim.sh: no such file or directory`, or colcon fails with
  `Syntax error: end of file unexpected` (Windows):** the clone has CRLF line
  endings. Run `git config --global core.autocrlf input`, delete the clone, clone it
  again, then `docker compose build` (and `docker compose down -v` for dev mode).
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
`.github/workflows/docker.yml` builds `--target sim` for amd64 and arm64 on native
runners and pushes `ghcr.io/utra-art/timbot-sim`:
`:latest` and `:main` on pushes to `main`, `:docker` on pushes to the `docker`
branch (temporary, while this is being trialled), `:<tag>` for `v*` tags, and
`:<branch>` for manual runs (Actions → Docker image → Run workflow; only once the
workflow is on `main`). Pull requests that touch the Docker files or any
`package.xml` are built but not pushed.

After the first publish, make the package public (GitHub → UTRA-ART → Packages →
timbot-sim → Package settings → Change visibility), or members will need
`docker login ghcr.io` to pull it.
