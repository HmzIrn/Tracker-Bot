# Project Context: Surveillance Tracker Bot (Merged)

## Historical merged-checkout notes (not the current dashboard runbook)

## Overview

This is the **merged `Surveillance_Tracker_Bot`** project, combining:
1. **`Tracker-Bot`** — ROS 2 Jazzy + Gazebo Harmonic simulation with TurtleBot3 Waffle, SLAM, YOLO perception
2. **`IoT Project Hamza`** — Pre-built Flutter Windows desktop GUI dashboard with ROS 2 launcher cards
3. **Custom Navigation** — A* path planning, spline smoothing, Pure-Pursuit/PID/MPC path following

## Current active repositories and runtime

- Dashboard: D:\surveillance_app (Flutter source).
- ROS packages: D:\Yolo_detection\Tracker-Bot (this repository).
- Separate friend flutter_app attempt: not deployed.
- Runtime: WSL2 Ubuntu-24.04, ROS Jazzy, Gazebo Harmonic, Linux user hamza, ROS_DOMAIN_ID=30.
- Workspace: ~/wahab_ros_work; not renamed. Overlay: ~/wahab_ros_work/install/setup.bash.
- Generated dashboard scripts: ~/ros2_launcher/*.sh.
- Source links: ~/wahab_ros_work/src/{surveillance_sim,custom_navigation,vision_perception} → /mnt/d/Yolo_detection/Tracker-Bot/src/<package>.
- Existing map: ~/maps/sim_world.yaml; generated map prefix: ~/maps/auto_map. Bridge: ws://localhost:9090.

Active dashboard starts auto_map_manager. A valid map selects AMCL; otherwise auto mode can select SLAM/frontier exploration. The manager saves/validates and hands over to AMCL. Never run AMCL and SLAM together. It owns custom navigation children including A*, smoothing, and control. Separate AMCL/Custom Nav buttons are hidden; A* remains implemented. Fresh-map handover, A* movement, and camera streams still need target-machine manual validation.

## Environment

- **Host**: Windows + WSL2 Ubuntu 24.04
- **ROS 2**: Jazzy, Gazebo Harmonic (`gz-sim` 8), `colcon`
- **WSL Workspace**: `~/wahab_ros_work` (overlay workspace — takes priority over `/opt/ros/jazzy`)
- **Domain**: `ROS_DOMAIN_ID=30`
- **GPU**: NVIDIA (d3d12 driver), but PyTorch CUDA 13.0 vs driver 12.5 mismatch → CPU inference only
- ROS commands, builds, and tests run in WSL. GUI (`surveillance_app.exe`) runs on Windows.

## Project Structure

```text
Surveillance_Tracker_Bot/
├── gui/                           # Pre-built Flutter Windows dashboard
│   ├── surveillance_app.exe       # Main executable (double-click to launch)
│   ├── flutter_windows.dll
│   ├── data/
│   │   ├── app.so                 # Compiled Dart code (CANNOT be recompiled — no Flutter SDK)
│   │   ├── flutter_assets/
│   │   └── icudtl.dat
│   └── ...
├── backend/                       # FastAPI + AI Commander servers
│   ├── main.py                    # FastAPI/PostgreSQL API (port 8000)
│   ├── ai_server.py               # AI Commander API (port 5050)
│   ├── mock_ros.py                # Mock ROS publisher for offline testing
│   └── setup_local_db.py
├── ros2_ws/                       # ROS 2 workspace
│   ├── src/
│   │   ├── surveillance_sim/      # Gazebo world, cameras, actor, launch files
│   │   ├── vision_perception/     # YOLOv8n person detection + activity classification
│   │   └── custom_navigation/     # A* planner + spline smoother + PID/MPC controller
│   ├── maps/
│   │   ├── sim_world.pgm          # 340x340, 0.05 m/cell static occupancy map
│   │   └── sim_world.yaml
│   ├── scripts/
│   ├── context.md                 # THIS FILE
│   ├── changelog.md
│   ├── INTERFACES.md              # Stable integration contract
│   └── run_sim.ps1
├── scripts/
│   ├── install_nav_to_wsl.sh      # Syncs packages + override to WSL, rebuilds
│   ├── sync_wsl_workspace.ps1
│   └── setup_backend_wsl.sh       # Creates ~/db_env, ~/ai_env, installs PostgreSQL
├── launch_project.ps1
└── README.md
```

## How the Flutter App Works (CRITICAL)

Historical note: the old prebuilt GUI had hardcoded commands. The active dashboard source is D:\surveillance_app; process definitions and settings live in its Dart source. Do not use the old card list below as the current runbook.

### Historical prebuilt GUI command mapping (not the active dashboard)

| Card | WSL Command |
|:-----|:------------|
| **Gazebo** | `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` |
| **ROSBridge** | `ros2 launch rosbridge_server rosbridge_websocket_launch.xml` |
| **Localization** | `ros2 launch nav2_bringup localization_launch.py map:="$HOME/maps/sim_world.yaml" use_sim_time:=True` |
| **Custom Nav** | `ros2 launch custom_navigation custom_nav.launch.py` |
| **Cam Compress** | `ros2 run image_transport republish --ros-args ... -r in:=/surveillance_camera/image_raw -r out/compressed:=/surveillance_camera/image_raw/compressed` |
| **YOLO** | `ros2 run vision_perception yolo_node` (sources `~/yolo_env`) |
| **RViz** | `ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True` |
| **DB API** | `~/db_env/bin/uvicorn main:app --host 0.0.0.0 --port 8000` |
| **AI Server** | `~/ai_env/bin/uvicorn ai_server:app --host 0.0.0.0 --port 5050` |
| **Mock** | `python3 ~/ros2_launcher/mock_ros.py` |

### The `turtlebot3_gazebo` Override (KEY FIX)

This describes an older executable. The active dashboard uses the configured surveillance_sim launch directly; see the current runtime section above.

**Fix**: We override `turtlebot3_world.launch.py` inside `~/wahab_ros_work/src/turtlebot3_simulations/turtlebot3_gazebo/launch/` so it redirects to our `surveillance_sim surveillance_world.launch.py` with `robot:=true bridge_clock:=true`. Because `~/wahab_ros_work` is a ROS 2 overlay workspace, our version takes priority over `/opt/ros/jazzy/`.

**Result**: When the user clicks the Gazebo card in the Flutter app:
- Our surveillance world launches (16m × 16m room, walls, pillars, crates, cameras, actor)
- TurtleBot3 Waffle spawns at (6.2, 6.0) inside the world
- `/clock` bridge runs (needed for `use_sim_time`)
- Camera bridges activate (overhead + corner)

The `install_nav_to_wsl.sh` script automatically applies this override during sync.

## ROS 2 Packages

### surveillance_sim
- **Gazebo world**: 16m × 16m room, perimeter walls, 2 pillars, 2 crates, 2 cameras, 1 animated actor
- **Launch files**: `surveillance_world.launch.py` (main), `robot_mapping.launch.py` (robot+SLAM+RViz)
- **Bridges**: camera images, clock, TB3 topics (scan, odom, tf, cmd_vel, imu, joint_states)
- **Maps**: `sim_world.pgm` (340×340, 0.05 m/cell)

### vision_perception
- **YOLOv8n inference**: CPU-only person detection on overhead + corner cameras
- **Activity classification**: Walking / Running / Staying (speed-based, 2s window)
- **Goal publisher**: `/goal_pose` after 5s dwell in Staying state
- **Annotated streams**: `/yolo/annotated/compressed`, `/yolo/corner/annotated/compressed`

### custom_navigation (3-Stage Stack + Localization Gate)
- **bringup_gate_node** (`localization_gate.py` + `map_validator.py`): Validates map YAML + referenced image, checks `/map`, `/scan`, `/odom`, `odom -> base_footprint`, `map -> odom`, and `/amcl_pose` freshness (`<= 3.0 s`), seeds stamped `/initialpose` at `(6.2, 6.0)` when `auto_initial_pose:=true`, and publishes `/localization_state`, `/localization_ready`, and `/localization_error`.
- **planner_node**: 8-connected A* + Bresenham LOS pruner → `/planned_path` (`require_localized:=true` gates out `/odom`-only fallback until AMCL is ready; computes `0.75 m` human standoff and supports dynamic replanning).
- **smoother_node**: CubicSpline interpolation (160 samples) → `/smoothed_path`
- **tb3_mpc_controller**: Adaptive Pure-Pursuit+PID (`hybrid` mode) or SLSQP MPC (`mpc` mode) → `/cmd_vel`
- **frontier_explorer_node** (`frontier_explorer.py`): Autonomous SLAM frontier detector & explorer (`nav_mode:=slam`, `explore:=true`), sends one frontier goal at a time through `planner_node`, supports `/exploration_cmd` (`start`, `pause`, `resume`, `stop`, `save`), publishes `/exploration_status`, and saves validated maps via `map_saver_cli` to `output_map_prefix` (default `~/maps/auto_map`).
- **auto_map_manager** (`auto_map_orchestrator.py`): Mode orchestrator (`mapping_mode`: `auto` | `localize_existing` | `create_map`, `existing_map_yaml`, `output_map_prefix`, `auto_explore_first_run`) with mutual exclusion between SLAM and AMCL, publishing `/orchestrator_state` and executing safe SLAM-to-AMCL handover (`checking_map -> mapping -> saving_map -> starting_localization -> localized`).

## ROS Topics Contract

| Topic | Type | QoS | Description |
|:------|:-----|:----|:------------|
| `/map` | OccupancyGrid | TRANSIENT_LOCAL | Static or SLAM map |
| `/amcl_pose` | PoseWithCovarianceStamped | — | Robot localization pose |
| `/goal_pose` | PoseStamped | — | Navigation goal (frame: `map`) |
| `/flutter_goal` | PoseStamped | — | Goal from Flutter GUI |
| `/planned_path` | Path | TRANSIENT_LOCAL | A* planned path |
| `/smoothed_path` | Path | TRANSIENT_LOCAL | Spline-smoothed path |
| `/nav_status` | String | — | `idle`, `planning`, `following`, `reached`, `failed` |
| `/cmd_vel` | Twist | — | Robot velocity commands |
| `/scan` | LaserScan | — | LiDAR scan data |
| `/odom` | Odometry | — | Robot odometry |
| `/surveillance_camera/image_raw` | Image | — | Overhead / upper view camera (30 Hz) |
| `/surveillance_camera/image_raw/compressed` | CompressedImage | — | Compressed overhead (via image_transport) |
| `/corner_camera/image_raw` | Image | — | Corner / main room camera (10 Hz) |
| `/tb3_camera/image_raw` | Image | — | TurtleBot3 onboard live RGB camera (10 Hz) |
| `/yolo/annotated/compressed` | CompressedImage | — | Annotated overhead JPEG |
| `/yolo/corner/annotated/compressed` | CompressedImage | — | Annotated corner JPEG |
| `/person_activity` | String | — | `Walking`, `Running`, `Staying` |

## WSL Environment State

| Path | Status | Purpose |
|:-----|:-------|:--------|
| `~/wahab_ros_work/` | Built (overlay) | ROS 2 workspace (surveillance_sim, vision_perception, custom_navigation, turtlebot3_gazebo override) |
| `~/maps/sim_world.*` | Synced | Static map for AMCL localization |
| `~/ros2_launcher/` | App-generated | Bash scripts written by surveillance_app.exe (overwritten on every app start) |
| `~/yolo_env/` | Created | Python venv with --system-site-packages for ultralytics |
| `~/db_env/` | Optional | FastAPI + psycopg2 for DB API server |
| `~/ai_env/` | Optional | AI Commander server |

## Setup Instructions

### First-time setup (run once):
```powershell
# From Windows PowerShell in Surveillance_Tracker_Bot/
wsl -d Ubuntu-24.04 -- bash -l scripts/install_nav_to_wsl.sh
```
This syncs all 3 ROS packages + maps + the turtlebot3_gazebo override into `~/wahab_ros_work` and rebuilds.

### Running the project:
1. Run the active dashboard from D:\surveillance_app.
2. Start its managed stack; auto_map_manager owns localization and navigation children.
3. Optional: **RViz** for map visualization, **DB API** / **AI Server** for backend features

### Manual ROS 2 commands (in WSL):
```bash
source /opt/ros/jazzy/setup.bash
source ~/wahab_ros_work/install/setup.bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=waffle

# Launch surveillance world with robot
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py  # Uses our override

# Or launch directly with more options
ros2 launch surveillance_sim surveillance_world.launch.py robot:=true bridge_clock:=true localization:=true nav:=true rosbridge:=true rviz:=true

# Run perception
ros2 run vision_perception yolo_node

# Run tests
cd ~/wahab_ros_work && colcon build --symlink-install && pytest -q
```

## World Geometry

- 16m × 16m room, walls at ±8, wall thickness 0.2m
- `pillar_nw` (-3.5, 3.5, 0.8×0.8), `pillar_ne` (3.5, 3.5, 0.8×0.8)
- `crate_sw` (-4.0, -4.5, 1.2×1.2, yaw 0.2), `crate_se` (4.5, -4.0, 1.5×1.0, yaw -0.15)
- Cameras: overhead (0,0,12.2), corner (-7,-7,2.3)
- Actor: `human_subject` animated loop (27s cycle: 12s idle, 4s walk, 2.8s run, 8s walk return)

## Known Limitations

0. **Nested flutter_ui reference**: this is an older UI and is not the active dashboard. Use `D:\\surveillance_app` for the maintained Flutter source, current settings, and WSL process manager.

1. **Cannot recompile app.so** — no Flutter SDK on Windows. Must work with hardcoded commands.
2. **CPU-only inference** — PyTorch CUDA 13.0 vs WSL driver 12.5 mismatch
3. **App overwrites `~/ros2_launcher/*.sh`** on every start — do not manually edit those scripts
4. **RTF ~0.63-0.80** on this hardware with two cameras + YOLO
5. **Overhead camera weak person detection** due to small actor pixel size (~15×16 px)
6. **Activity classification confused** in Running segments — only 4/25 nearest-track samples correctly classified as Running

## Commitments for Future LLMs

- **Preserve the `turtlebot3_gazebo` override** — this is what makes the Flutter app work with our world
- **Keep `Tracker-Bot` and `IoT Project Hamza` folders untouched** — they're the originals
- **Always run `install_nav_to_wsl.sh`** after changing any ROS package — it syncs everything
- **Use `ROS_DOMAIN_ID=30`** for all ROS 2 operations
- **Never put `pkill -f "gz sim"` inside `bash -lc "..."`** — it kills bash itself
- **Always use `BypassSandbox: true`** for `wsl` commands in Antigravity
- **Workspace path has spaces** — always quote paths
