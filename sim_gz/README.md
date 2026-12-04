# Gazebo simulation (gz-sim 8 / Harmonic)

This runs the object-pickup mission in Gazebo. It uses the same mission code that drives the real rover:
the rotating ToF, the Semantic Mapping Engine map, and the drum/DUM-E pick decisions.

```
sim_gz/build_world.py ─► worlds/garage_pickup.sdf (+ .scenario.json)   same layout as the Python sim
models/screw_bot/      ─► diff-drive rover, front ToF head on a yaw joint,
                           4x4 gpu_lidar (= VL53L5CX zones, 60 Hz, 12° down), bumper contact sensor
dock_server/sim/gz_rover_io.py ─► RoverIO over gz-transport, lockstep stepping
```

## Run it

**With Docker (no local Gazebo or ROS):**

```bash
sim_gz/docker/run.sh                 # headless, simulated DUM-E arm; prints what was picked and how
sim_gz/docker/run.sh --no-arm        # drum only; big objects stay mapped as obstacles
sim_gz/docker/run.sh --gui           # Gazebo GUI on your X server
sim_gz/docker/run.sh --test          # Gazebo integration tests
```

The first run builds `screw-bot/gz` (Ubuntu 24.04 + Gazebo Harmonic, ~2.5 GB). If you already have
an image with `gz sim` 8 and `python3-gz-transport13`, reuse it with `BASE=<image> sim_gz/docker/run.sh`.
Files are copied into the container (`docker cp`), so snap Docker and hidden directories are fine.

**Natively (Ubuntu 24.04 with Gazebo Harmonic, or ROS 2 Jazzy's `ros-jazzy-ros-gz`):**

```bash
source /opt/ros/jazzy/setup.bash      # only if Gazebo came with ROS
python3 -m venv --system-site-packages venv   # the venv must see the gz python bindings
venv/bin/pip install numpy scipy pyyaml shapely websockets
venv/bin/pip install --no-deps -e ../Semantic-Mapping-Engine/packages/semantic_mapping_core
venv/bin/python -m dock_server.mission.run_pickup --gz --gui -v
```

**With the real DUM-E executor:** start `robot/server.py --sim --no-hardware` in `dum-eevee`
(DUM-E's own Gazebo arm) or `--mock`. Then:

```bash
python -m dock_server.mission.run_pickup --gz --arm ws://localhost:8765
```

Every pick sends the real RGC/1 program (`pick_front` → `place_right` → `G28`) to the executor, which
validates and plans it as on hardware. The rover world removes the object once the program finishes.

## What is simulated by Gazebo, and what is emulated

| Part | How |
|---|---|
| Base motion, collisions, bumper | Gazebo physics (DiffDrive, contact sensor on the chassis) |
| Rotating ToF head | Gazebo: yaw joint (velocity control), 4×4 `gpu_lidar` with rays on the VL53L5CX zone centres; the bridge sweeps it ±135° at 180°/s like the firmware |
| Pose estimate | Gazebo ground truth, plus `--pose-error` m of slowly wandering error (stands in for EKF + CCTV) |
| Magnetic drum + bin-drop sensor | Bridge: ferrous objects under the drum are removed, and a bin-drop event fires 0.78 s later |
| FPV fastener detector | Bridge: ferrous objects in the camera's floor footprint, with 5 mm noise (stands in for YOLO) |
| DUM-E arm | Bridge: removes the object on the taught `front` spot, optionally after the real executor runs the program |

The simulation runs **in lockstep**: the world stays paused, and each 20 ms control tick requests exactly
5 × 4 ms physics steps. Runs are repeatable. A slow machine (CPU rendering, a laptop) runs slower
than real time instead of losing sensor data.

## Topics

| Topic | Type | |
|---|---|---|
| `/model/screw_bot/cmd_vel` | `gz.msgs.Twist` | base command |
| `/model/screw_bot/joint/head_yaw/cmd_vel` | `gz.msgs.Double` | head rate (rad/s) |
| `/world/garage_pickup/model/screw_bot/joint_state` | `gz.msgs.Model` | head angle |
| `/screw_bot/tof` | `gz.msgs.LaserScan` | 16 rays, bottom row first, right→left |
| `/world/garage_pickup/model/screw_bot/link/chassis/sensor/bumper/contact` | `gz.msgs.Contacts` | bumper |
| `/world/garage_pickup/pose/info` | `gz.msgs.Pose_V` | ground-truth poses |

Change the layout by editing `demo_world()` in `dock_server/sim/pickup_world.py`, or pass `--seed`.
The world file is regenerated on every `--gz` run.

## Full garage scenarios

The evaluation scenarios (a 6 × 4 m bay with walls, a parked sedan, a workbench, a tool chest, a shelf
and 20–57 objects) also run in Gazebo, scored against the same ground truth as the Python sweep:

```bash
python -m sim_gz.build_world --garage full --seed 1              # just write the world (open it with gz sim)
python -m dock_server.sim.evaluate --backend gz --difficulty full --seeds 1 --jobs 1
```

Inside Docker, copy the repo in as `run.sh` does and run the second command there.

**Using more cores.** A single Gazebo world barely uses more than one. Physics and every system
plugin run one after another in one thread, the rendered ToF has a render thread, and lockstep
waits on a Python round trip each tick. A full garage mission therefore runs at about real time
however many cores you have. To use a big machine, run **several worlds at once**:

```bash
python -m dock_server.sim.evaluate --backend gz --difficulty full,hard --seeds 1-2 --jobs 4
```

Each job is its own `gz sim` process with its own `GZ_PARTITION`, so the identically named topics
of parallel worlds never mix. Budget about 1 core and 0.6 GB of RAM per world with CPU rendering.
A real GPU (EGL) speeds up the ToF rendering, but one world stays bound by the single physics thread. A full garage
mission is about 25–35 min of sim time. In lockstep with CPU rendering it runs at roughly real time
on an idle machine.
