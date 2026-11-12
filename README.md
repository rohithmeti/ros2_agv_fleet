# ros2_agv_fleet - AprilTag AGVs, a 5-AGV warehouse fleet and a fleet manager (ROS 2 Humble + Gazebo Fortress)



This workspace contains three layers, each built on the one below:

| Layer | What it is | Packages | Start with |
|---|---|---|---|
| **1. AGV navigation** | One differential-drive AGV that navigates **only with AprilTags on the floor**: tags are the nodes of its map, lanes between tags are the edges. Two cameras + TF give its position, Dijkstra its route, a lidar gate stops it in front of obstacles. No Nav2, no AMCL, no lidar map. | `agv_tag_nav`, `my_bot_description` | `ros2 launch agv_tag_nav agv01_navigation.launch.py` |
| **2. AGV fleet (simulation)** | **Five** of those AGVs (numbered, coloured) in a 30 x 50 m warehouse, each with its own namespace, TF prefix, navigation stack and **charging station**; RViz with one goal button per robot. | `agv_fleet`, `agv_rviz_tools` | `ros2 launch agv_fleet fleet.launch.py` |
| **3. Fleet manager (agv_fms)** | Tasks (delivery, patrol, go-to, charge) are **auctioned**: every AGV's fleet adapter bids with a prediction of **time and battery** (on a **bidirectional** tag graph), the best bid wins, the AGV executes it and recharges by itself. Planning core **derived from Open-RMF**, everything around it written for this application. | `agv_fms/*` | `ros2 launch fms_bringup fms.launch.py` |

Everything runs in simulation on one computer. Nothing here has been run on a real robot yet.

![The five AGVs on their dock tags in front of their charging stations (Gazebo)](docs/media/fleet_charging_stations.png)
*The five AGVs (agv1-agv5) on their dock tags in front of their charging stations, in Gazebo.*

---

## Contents
1. [Prerequisites](#1-prerequisites)
2. [Install and build](#2-install-and-build)
3. [Quick start](#3-quick-start)
4. [Layer 1 - one AGV with AprilTag navigation](#4-layer-1---one-agv-with-apriltag-navigation)
5. [Layer 2 - the five-AGV fleet](#5-layer-2---the-five-agv-fleet)
6. [Layer 3 - the fleet manager (agv_fms)](#6-layer-3---the-fleet-manager-agv_fms)
7. [How the AGV navigation works](#7-how-the-agv-navigation-works)
8. [How the fleet manager works](#8-how-the-fleet-manager-works)
9. [Topics, frames and messages](#9-topics-frames-and-messages)
10. [Tools: mapping, tag maps, drift check](#10-tools-mapping-tag-maps-drift-check)
11. [Measured results](#11-measured-results)
12. [Repository layout](#12-repository-layout)
13. [Troubleshooting](#13-troubleshooting)
14. [Known limits and roadmap](#14-known-limits-and-roadmap)
15. [Credits and licences](#15-credits-and-licences)

---

## 1. Prerequisites
* **Ubuntu 22.04** with **ROS 2 Humble** (`ros-humble-desktop`), see the [official install guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
* **Ignition Gazebo Fortress** (comes with `ros-humble-ros-gz`).
* A **GPU** is strongly recommended: Gazebo renders 10 cameras and 5 lidars for the fleet. Measured on a laptop with an
  RTX 3060 Laptop GPU and 16 GB RAM. On a hybrid-graphics laptop make sure Gazebo runs on the discrete GPU
  (e.g. `system76-power graphics nvidia` / `prime-select nvidia`).
* **Internet on the first run**: the warehouse uses Gazebo Fuel models (building, shelves, pallets, charging station,
  about 15 MB), downloaded once into `~/.ignition/fuel`.
* About 2 GB free disk for the build.

## 2. Install and build
```bash
# 1. system packages
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-rosdep \
  ros-humble-ros-gz ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-tf2-ros-py ros-humble-teleop-twist-keyboard \
  ros-humble-slam-toolbox ros-humble-nav2-map-server \
  python3-opencv python3-numpy python3-scipy python3-pil python3-yaml \
  libeigen3-dev libccd-dev nlohmann-json3-dev libyaml-cpp-dev
#   ros-gz            -> Gazebo Fortress + ROS bridge
#   slam-toolbox, nav2-map-server -> only for mapping a new world (section 10)
#   eigen, ccd, nlohmann-json, yaml-cpp -> the fleet manager (C++)
#   No separate AprilTag library: the detector uses OpenCV's built-in AprilTag 36h11 dictionary (cv2.aruco).

# 2. get the code (private repository: log in first, e.g. `gh auth login`)
git clone https://github.com/rohithmeti/ros2_agv_fleet.git ~/ros2_agv
cd ~/ros2_agv

# 3. build everything (the first build takes ~3-5 minutes: fms_traffic is a large C++ library)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```
In **every new terminal**: `source ~/ros2_agv/install/setup.bash`.
With `--symlink-install`, edits to existing Python / launch / YAML / RViz files apply on the next launch; **new files and
any C++ change need a rebuild** (`colcon build --symlink-install --packages-select <package>`).
Optional: `sudo rosdep init; rosdep update; rosdep install --from-paths src --ignore-src -y`.

## 3. Quick start
```bash
# terminal 1: warehouse + 5 AGVs + their navigation + RViz (navigation and RViz start after 40 s)
ros2 launch agv_fleet fleet.launch.py
#   wait for 5 lines "localised from tag 30x (down)"

# terminal 2: the fleet manager
ros2 launch fms_bringup fms.launch.py

# terminal 3: watch the fleet
ros2 run fms_bringup fms_status

# terminal 4: give it work
ros2 run fms_bringup fms_task delivery 128 57 --wait 3     # pick up at tag 128, drop at tag 57
ros2 run fms_bringup fms_task patrol 99 137 --loops 2
```
Stop: `Ctrl+C` in each terminal. If anything stays alive after a crash: `src/agv_tag_nav/scripts/stop_all.sh`.
How to launch - from the dashboard, or one part per terminal: **[START.md](START.md)** · what each part does and how to check it: [STEP_BY_STEP.md](STEP_BY_STEP.md).

---

## 4. Layer 1 - one AGV with AprilTag navigation

### 4.1 The robot `agv_01`
A 0.60 x 0.515 m differential-drive AGV (two 0.20 m drive wheels, four 63 mm swivel casters), 2D lidar at 0.29 m, a **front
camera** (80 deg) and a **down camera** under the chassis (140 deg, lens 7 cm above the floor). Model:
`src/my_bot_description/urdf/agv_01.urdf.xacro`, one parametric xacro used by every robot:

| xacro argument | default | meaning |
|---|---|---|
| `ns` | `''` | topic namespace and TF prefix (`agv3` -> `/agv3/cmd_vel`, frame `agv3/base_link`) |
| `body_rgba` | dark grey | colour of the chassis plate and side panels |
| `number` | `''` | digit drawn on the top cover (seven-segment, real geometry) |
| `cam_hz`, `front_px`, `down_px` | 30, 800, 640 | camera rate and image sizes |
| `lidar_hz`, `lidar_samples`, `lidar_range` | 10, 720, 12.0 | lidar rate, points per turn, range |
| `jack` | `false` | `true`: jacking AGV with a lift plate (below). The fleet uses `true` |
| `casters` | `fixed` | caster physics: `fixed` or `swivel` (below) |

Gazebo's diff-drive limits acceleration (0.8 m/s^2 up, 1.0 m/s^2 braking, 2.5 rad/s^2), so speed never jumps.

**Jack (`jack:=true`).** A lift plate (0.40 x 0.36 m, centred on the drive axle) lies on the top cover and is raised by a
centre column with four guide rods: prismatic joint `lift_joint`, stroke **60 mm in 3 s** (20 mm/s), like the lifting
units of warehouse "latent" AGVs. Command: `/<ns>/jack/cmd` (`std_msgs/Float64`, lift height in m, **0 .. 0.06 only**);
the height is `lift_joint` in `/<ns>/joint_states`.
```bash
ros2 topic pub --once /agv3/jack/cmd std_msgs/msg/Float64 "{data: 0.06}"     # up   (0.0 = down)
```
What changes on the robot with a jack:
* **Lidar in the nose.** The plate covers the top, so the lidar sits in the front of the chassis (scan plane 0.21 m)
  and looks **forward only (183 deg)**. It sees the whole stop corridor ahead and, unlike the top lidar, the *bodies* of
  other robots. It does **not** see beside or behind the robot: only about a quarter of the area the body sweeps
  when turning on the spot is watched (section 7.5).
* The number is on the lift plate (moves with it); the e-stop button stands on the cover in front of the plate.
* Gazebo drive: `JointPositionController` in velocity mode (constant speed, holds its height under load, nothing to
  tune). Measured: 0 -> 60 mm in 3.0 s, held at 60.00 mm; with a 20 kg box on the plate 4.4 s, the box rose 60 mm and
  stayed on the plate while driving. Do not send values below 0: the plate then parks on its lower end stop and stays
  there until the robot is spawned again (a limit of the physics engine, explained at `lift_joint` in the xacro).
**Wheels and casters (`urdf/parts/wheels.xacro`).** The looks are meshes (tyre with rim, spokes and wheel nuts; caster
with mount plate, swivel bearing, fork and wheel), written by `scripts/make_part_meshes.py` into
`models/agv_parts/meshes/`. The physics uses simple shapes, chosen by a test drive on a flat floor (3 m at 0.6 m/s,
360 deg on the spot at 1 rad/s, an L course with a reverse; odometry against Gazebo's ground truth, 2026-11-12):

| | turn: odometry error | L course: odometry position error | centre wander in the 360 deg turn |
|---|---|---|---|
| before: wheel = one 45 mm wide cylinder, ball casters | -8.8 % (329 of 360 deg) | 92 mm | 0.4 mm |
| now: 4 mm contact band, casters `fixed` | -0.8 % | 7 mm | 0.05 mm |
| 4 mm contact band, casters `swivel` | +0.2 % | 6 mm | 2.0 mm |

* **Drive wheel:** a wide cylinder touches the floor on its inner edge, so the real track was 0.425 m and not the 0.47 m
  the odometry uses. Now a 4 mm band of the full radius in the middle of the tread carries the wheel; a second cylinder
  of the wheel's full width, 1 mm smaller, is there for bumping into things.
* **Casters `fixed` (default, used by the fleet):** each caster is one rigid part with a ball without friction at the
  wheel's place. Nothing to swivel, so nothing drags or kicks; the caster wheels do not turn in the picture.
* **Casters `swivel`:** a real fork joint and wheel joint per caster (8 more joints per robot). They swivel and roll
  like the real thing and drive just as straight; when they flip over after a turn or a reverse they push the robot
  about 2 mm sideways. Tested on the flat floor alone and with a pallet, not in the fleet.
* In all three: straight-line slip 0.0 %, no roll, pitch or height change (< 0.03 mm), each drive wheel carries
  78-83 N of the robot's 291 N (150-155 N with a pallet on the jack) - far more than the 0.8 m/s^2 start needs.

The original concept model is kept as `urdf/agv_01_concept.urdf`.

### 4.2 The warehouse and the tag grid
`src/my_bot_description/worlds/warehouse_ortho.sdf`: the Gazebo "Tugbot" warehouse (30 x 50 m) with
**297 AprilTags** (36h11, 0.20 m black square) on the floor: 282 on an orthogonal grid along the aisle centre lines,
plus 15 for the charging area (5 dock tags 301-305 and a "dock spine" 282-291). Lanes join only neighbouring tags, are
parallel or perpendicular, never diagonal, never through a rack: **463 lanes**, all usable in both directions.
The tag table (id -> x, y, yaw, lanes, docks) is `src/agv_tag_nav/config/tag_map_warehouse_ortho.yaml`; the world and the
table are generated from the same script, so they always agree.

**Pallets.** Three pallets stand over dead-end tags (119, 125, 15), where no other robot passes:
`pallet_1 .. pallet_3`, written by `src/agv_tag_nav/scripts/add_pallets.py` into the world and listed under `pallets:` in
the tag table (floor tag, pose, leg tag ids). One pallet = an **EPAL 6 half pallet** (800 x 600 x 144 mm, 9.5 kg: the
standard size that fits a 0.6 m robot) fixed on a steel carrier with four legs, 26.5 kg together:

| | |
|---|---|
| carrier | 0.82 x 0.82 m, legs 40 mm. **Free width between the legs 0.74 m in both directions**: the robot body is 0.515 m, its safety corridor 0.615 m, so 6 cm are left on each side; the legs are 0.52 m from the centre, outside the 0.44 m the padded body sweeps when turning. The robot can enter from any side and turn underneath |
| lift pad | 0.290 m above the floor: 25 mm above the lowered jack plate (0.265 m); the raised plate (0.325 m) lifts the legs **35 mm** off the floor |
| leg tags | two AprilTags 36h11, black square **0.10 m**, on the two legs the robot drives towards (ids 401/402, 403/404, 405/406: left/right leg), centre 0.095 m above the floor - below the lidar plane, so the plates are no obstacle |

The pallet is carried by friction alone (plate and pad: friction 1.0), no joint is made. Measured (2026-11-12): driving
under and turning 90 deg under the pallet does not touch it; lift 35.0 mm, no tilt; 3 m at 0.6 m/s with the drive's full
acceleration and braking, 360 deg on the spot and an L course with a reverse: the pallet moved **< 0.1 mm** on the plate
(1.6 mm when picked up 5 cm off centre); lowered, it stands on its legs again and the robot drives away without moving
it. With the navigation stack in the warehouse: tag 121 -> under pallet_1 (tag 119) -> lift -> turn round and carry it
to tag 121 -> lower -> drive on to tag 1: no safety stop, 0.8 mm slip.
The front camera sees both leg tags from 2.25 m down to 0.75 m in every picture (fleet setting 480 px; single robot
800 px: from 3 m), published by `tag_detector` as `det_front_401` ... The detector takes every tag for a 0.20 m floor
tag, so the **distance of a leg tag reads twice too far** (direction and angle are right): halve it, or give the
detector the size per id, when docking on these tags is built. The localiser ignores them (they are not flat on the floor).
Limits: a carried pallet is wider than the robot (0.82 m; 0.58 m from the centre to a corner when turning), and neither the
lane planner nor the safety stop knows that - the three places and the lanes to them have the room (1.0 m), not every
tag in the warehouse has.

### 4.3 Run one AGV
```bash
ros2 launch agv_tag_nav agv01_navigation.launch.py       # Gazebo + navigation + RViz; the AGV starts on tag 1 (centre of the floor)
```
Wait for `localised from tag 1 (down)`. Then give a goal:
* **RViz:** toolbar **2D Goal Pose** (or **Publish Point**), click on a tag (the nearest tag within 0.6 m becomes the goal).
* **Terminal:** `ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 253}"` (`-1` cancels); state: `ros2 topic echo /agv/status`.
* **By hand:** Gazebo's left panel (Teleop): tick the keyboard box, click the 3D view, use the keys (passes through the safety stop).

Options: `layout:=grid` (older map with diagonal lanes), `rviz:=false`, `x:= y:= yaw:=` (start pose, must be on a tag).

---

## 5. Layer 2 - the five-AGV fleet

### 5.1 Run
```bash
ros2 launch agv_fleet fleet.launch.py                     # world + agv1..agv5 + 5 navigation stacks + RViz
ros2 launch agv_fleet fleet.launch.py count:=3 rviz:=false   # only agv1..agv3, no RViz
ros2 launch agv_fleet fleet_sim.launch.py                 # only the world and the robots, then:
ros2 launch agv_fleet fleet_nav.launch.py                 # their navigation (+ rviz:=true)
ros2 launch agv_fleet agv5.launch.py                      # one robot into an already running world
```
Send one robot somewhere without the fleet manager:
```bash
ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"      # agv3 to tag 1
ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 303}"    # agv3 home
```
**RViz:** the toolbar has **agv1 goal ... agv5 goal**: choose the robot's button and click near a tag. The display panel
shows every robot's model, route (green line) and lidar.

### 5.2 The robots
| Robot | Number / colour | Charging station (x = 14.7) | Dock tag = start tag | Start (x, y) |
|---|---|---|---|---|
| agv1 | 1, black | charging_station | 301 | (14.0, -10.6) |
| agv2 | 2, red | charging_station_2 | 302 | (14.0, -8.6) |
| agv3 | 3, blue | charging_station_3 | 303 | (14.0, -6.6) |
| agv4 | 4, green | charging_station_4 | 304 | (14.0, -4.6) |
| agv5 | 5, orange | charging_station_5 | 305 | (14.0, -12.6) |

Each robot has its own folder `src/agv_fleet/robots/agvN/`: `agvN.urdf.xacro` (its identity: namespace, colour, number,
sensor settings), `agvN.urdf` (expanded), `robot.yaml` (number, colour, station, dock tag, start pose, topics, frames),
`nav_params.yaml` (its navigation parameters) and `agvN.launch.py`. These folders are **generated**: change
`src/agv_fleet/config/fleet.yaml` (robots, world, sensor settings) or `config/charging_stations.yaml`, then run
`python3 src/agv_fleet/scripts/make_fleet.py` and rebuild. Adding a robot is described in
[src/agv_fleet/README.md](src/agv_fleet/README.md).

### 5.3 Sensor settings for five robots
Gazebo draws every camera image and lidar scan inside its simulation loop, so with 5 robots the sensors set the speed of
the simulation. `config/fleet.yaml`: cameras 10 Hz, front 480 px, down 320 px; lidar 5 Hz, 360 points, 5 m range
(the safety stop looks 3 m ahead). Result: about 0.75-0.9 x real time; a short pause (tens of ms) at every lidar round
is still visible as a slight stutter. Everything runs on simulated time, so it is only slower, not less accurate.

---

## 6. Layer 3 - the fleet manager (agv_fms)
Details: [src/agv_fms/README.md](src/agv_fms/README.md).

### 6.1 Run
```bash
ros2 launch agv_fleet fleet.launch.py         # the fleet must be running and localised first
ros2 launch fms_bringup fms.launch.py         # dispatcher + 5 fleet adapters + 5 battery simulators
ros2 run fms_bringup fms_status               # live table: mode, tag, goal, battery, active task, queue + task events
```

### 6.2 Give tasks
| Task | Command | What the robot does |
|---|---|---|
| delivery | `ros2 run fms_bringup fms_task delivery 128 57 --wait 3` | drive to tag 128, **jack up**, wait 3 s, drive to tag 57, **jack down**, wait 3 s (without a jack: only the waits) |
| patrol | `ros2 run fms_bringup fms_task patrol 99 137 --loops 2` | 99 -> 137 -> 99 -> 137 |
| go to | `ros2 run fms_bringup fms_task goto 57` | drive to tag 57 |
| charge | `ros2 run fms_bringup fms_task charge --robot agv2` | drive to its charger, charge to `recharge_soc` |

Options: `--robot agvN` (only that robot may take it), `--high` (high priority), `--id <name>`.
Tasks can also be published as `fms_msgs/msg/Task` on `/fms/task_request`, or sent to the service `/fms/submit_task`.
Tasks are given by hand (or by a script) for now; an automatic task generator for experiments is planned.

### 6.3 What happens to a task
1. `fms_task` calls `/fms/submit_task`; the **dispatcher** gives it an id (`task_1`, ...) and queues it.
2. The dispatcher opens an **auction**: `/fms/bid_notice`.
3. Every **fleet adapter** (one per AGV) predicts, with the task planner, what the task would cost *this* robot: from where
   it is (or will be after its current task), with its battery and its queue; it may need a charging stop first.
   It answers `/fms/bid_proposal` (or no bid, with the reason).
4. After all robots answered (or 2 s) the dispatcher picks the best bid (default: earliest predicted finish) and
   publishes `/fms/task_assignment`. The full bid table is printed in the dispatcher's terminal, e.g.
   ```
   auction task_1 (delivery, tags 128 57) evaluator quickest_finish:
       agv1   from tag  301  battery 100% ->  90%  queue 0  cost     0.0 ->    97.2 s (+  97.2)  finish t=582.9 s
       agv3   from tag  303  battery  27% ->  91%  queue 0  cost     0.0 ->   354.0 s (+ 354.0)  finish t=839.7 s
       agv4   from tag  304  battery 100% ->  91%  queue 0  cost     0.0 ->    87.2 s (+  87.2)  finish t=572.9 s
     -> winner agv4
   ```
5. The winner re-plans its queue with the new task (the planner may insert a charging stop) and executes it step by step:
   **GOTO** a tag (`/agvN/agv/goal_node` -> its navigator), **WAIT**, **CHARGE** (until the battery reports the recharge
   level). After the last task it **returns to its charger** and charges; new work interrupts that.
6. Progress: `/fms/task_state` (QUEUED, BIDDING, ASSIGNED, ACTIVE, COMPLETED with predicted vs actual time and battery,
   FAILED) and `/fms/robot_state` (1 Hz).

### 6.4 Settings: `src/agv_fms/fms_bringup/config/fms.yaml`
| Key | Default | Meaning |
|---|---|---|
| `dispatcher.evaluator` | `quickest_finish` | how the winner is chosen: `quickest_finish`, `least_added_cost`, `least_cost` |
| `dispatcher.bid_window_s` | 2.0 | wait at most this long for bids |
| `robot.v_max`, `a_max`, `w_max`, `alpha_max` | 0.6, 0.4, 1.0, 2.0 | motion limits used for the time prediction |
| `robot.battery.voltage / capacity_ah / charging_current` | 24 V / 0.5 Ah / 5 A | battery (deliberately small so that charging decisions show up within minutes) |
| `robot.ambient_power`, `tool_power`, `mass`, `friction` | 40 W, 0 W, 25 kg, 0.02 | power model |
| `robot.jack_height`, `jack_time`, `jack_timeout` | 0.06 m, 3 s, 15 s | delivery with a jack: lift height; time of one lift or lower (added to the predicted task time); the task FAILS if the jack is not at its height by the timeout |
| `robot.threshold_soc`, `recharge_soc` | 0.2, 1.0 | never plan below 20 %; charge to 100 % |
| `robot.return_to_charger_when_idle` | true | go home and charge after the last task |
| `initial_soc.agvN` | 1.0 | battery of each robot at start (battery simulator) |

---

## 7. How the AGV navigation works

### 7.1 Programs (package `agv_tag_nav`)
| Program | Responsible for | In -> Out |
|---|---|---|
| `tag_map_node` | where every tag is | tag map YAML -> static TF `map -> tag_<id>`, graph markers `/agv/graph` |
| `tag_detector` | finds tags in both cameras, measures their pose | images + camera_info -> TF `camera -> det_<cam>_<id>` |
| `tag_localizer` | robot position from a seen tag | detections + TF -> TF `map -> odom` |
| `tag_navigator` | route and driving | goal tag -> Dijkstra -> `cmd_vel_nav`, `agv/status` |
| `safety_stop` | lidar protection with the real footprint | `cmd_vel_nav` + `scan` -> `cmd_vel` |
| `graph.py`, `geom.py` | library: graph + shortest path, pose maths | |
All node topics are relative, so the same programs run as `/agvN/...` in the fleet (one configured instance per robot).

### 7.2 Frames
```
map ──(tag_localizer)──> odom ──(wheel odometry)──> base_footprint ──> base_link ──> camera_front_link ──> camera_front_optical_frame ──> det_front_<id>
 │                                                                              └──> camera_down_link  ──> camera_down_optical_frame  ──> det_down_<id>
 └──(static, from the tag map)──> tag_<id>
```
In the fleet every robot frame has the robot's prefix (`agv3/odom`, `agv3/base_footprint`, `agv3/det_down_57`); `map`
and `tag_<id>` are shared.

### 7.3 From a tag in the image to a robot position
1. The detector finds the four corners of a tag (OpenCV AprilTag 36h11, sub-pixel corners) and its id.
2. With the camera intrinsics and the known tag size (0.20 m) it solves the perspective-n-point problem
   (`solvePnP`, IPPE square): the tag pose in the camera optical frame, published as TF `camera -> det_<cam>_<id>`.
   TF chains it to the robot centre: `T_base_tag`.
3. **A tag only encodes its id.** Its world pose comes from the tag map table: `T_map_tag`. Therefore
   `T_map_base = T_map_tag * inverse(T_base_tag)`, and the localiser publishes `T_map_odom = T_map_base * inverse(T_odom_base)`.
   Between tags the robot position is the last correction plus wheel odometry.
4. Checks: the **down** camera sees a tag only from a few cm away, so its fix is exact and always accepted; the **front**
   camera fix is used within 2.5 m, blended in at 50 %; a jump > 0.6 m is ignored unless it repeats 8 times; tags seen at
   a grazing angle are rejected (the tag normal must point up - this also ignores the vertical tag on the charging stations).

### 7.4 Driving (`tag_navigator`)
* Route: Dijkstra on lane length over the tag graph.
* Per leg: **TURN** on the spot to the lane heading -> **DRIVE** along the lane (pure pursuit on a point 0.35 m ahead on the
  lane line) -> **CENTRE** on the tag with the down camera (stop tolerance 2 cm; map pose fallback 3 cm).
* **Tags on a straight run are driven over without stopping** ("node passed"); the robot stops and centres only where the
  route turns and at the goal (`stop_at_every_node:=true` restores stop-everywhere).
* Speed up to `v_max` 0.6 m/s, ramp-up 0.5 m/s^2, planned braking 0.4 m/s^2 towards the next stop, turning up to 1.0 rad/s.

### 7.5 Safety stop
Checks the lidar against the **real footprint** (0.60 x 0.515 m + 5 cm each side): slows down and stops in a corridor ahead
(stop distance = 0.08 m + 0.25 s x speed + speed^2 / 1.2), blocks a turn that would sweep the body into an obstacle, caps the
speed (0.8 m/s, 1.0 rad/s) and stops if the lidar or the commands go silent for 0.5 s. Robots avoid each other only with
this stop - there is no traffic management yet (section 14).

With the jack (the fleet) the lidar is in the nose and sees 183 deg forward: the corridor ahead of the nose is fully
covered and a robot ahead is detected at its body, but the turn check only sees what is in front of the nose (about
24 % of the swept area); an obstacle beside or behind a turning robot is not detected. Reversing was already limited
to creeping (0.05 m/s).

---

## 8. How the fleet manager works

### 8.1 Packages
| Package | Language | Role |
|---|---|---|
| `core/fms_utils` | C++ | small helpers used by the other core libraries |
| `core/fms_traffic` | C++ | navigation graph, time-optimal route planner with the vehicle's limits, trajectories, conflict detection, traffic schedule, negotiation, blockade (lane reservation) |
| `core/fms_battery` | C++ | battery system, motion and device power models, state-of-charge prediction |
| `core/fms_task` | C++ | task model (delivery, loop, charge), robot state, task planner (assignment and ordering, automatic charging) |
| `fms_msgs` | msg/srv | the interfaces of the fleet manager |
| `fms_common` | C++ lib | tag map -> **bidirectional** `fms_traffic` graph (every lane added both ways, dock tags = chargers, key `tag_<id>`); robot model from parameters; ROS <-> core time |
| `fms_fleet_adapter` | C++ node | per AGV: robot state, bidding, queue, execution, reporting |
| `fms_dispatcher` | C++ node | task intake, auctions, evaluators |
| `fms_battery_sim` | C++ node | per AGV: simulated battery |
| `fms_bringup` | launch / config / Python CLI | `fms.launch.py`, `fms.yaml`, `fms_task`, `fms_status` |
The four `core` packages are **derived from Open-RMF** and renamed; what was taken and what was changed is listed in
[src/agv_fms/core/NOTICE.md](src/agv_fms/core/NOTICE.md).

### 8.2 The bid of one AGV
* **Start state.** Idle robot: its nearest tag, heading and battery now. Busy robot: the predicted end of its current task
  (the remaining part of that task is planned from where the robot is). Automatic tasks (return to charger) do not count:
  new work interrupts them.
* **Plan.** The task planner orders the robot's waiting tasks plus the new one and predicts for each the finish time and
  the battery at the end. Travel times come from the route planner on the tag graph with the robot's speed, acceleration
  and turning limits; battery use from the motion model (mass, friction, inertia) plus constant ambient power. If the battery
  would drop below `threshold_soc`, the planner inserts a charging stop at the robot's own charger (charging time from the
  charging current).
* **Cost.** Sum of the tasks' finish times relative to their requested start (priority-aware cost of the task planner).
  The proposal carries the queue cost without and with the new task, the new task's predicted finish time and battery.
* **No bid** if the planner cannot place the task (battery too small even after charging, unknown tag, robot state unknown).

### 8.3 The auction
One auction at a time, so every bid is made on the latest queues. The dispatcher closes it when all live robots (seen on
`/fms/robot_state` in the last 5 s) have answered, or after `bid_window_s`. Evaluators:
`quickest_finish` (earliest predicted finish of the new task, default), `least_added_cost` (smallest increase of a robot's
queue cost: balances work), `least_cost`.

### 8.4 Execution
A task becomes steps: delivery = GOTO pickup, WAIT, GOTO dropoff, WAIT; patrol = GOTO a, then a <-> b (2 x loops - 1
legs, ending at b); go-to = GOTO; charge = GOTO charger, CHARGE. A GOTO is done when the navigator reports `ARRIVED`
for that tag and the robot is within 10 cm of it; a goal the navigator did not take is re-sent after 3 s.
The **battery simulator** drains with the same power model as the prediction and charges with `charging_current` while
the robot stands on its dock tag (the charger then powers the robot). On completion the adapter reports the actual time
and battery next to the prediction made at assignment - the basis for checking and calibrating the model.

---

## 9. Topics, frames and messages
### One AGV in the fleet (agv3 as example; a single robot uses the same names without `/agv3`)
| | |
|---|---|
| drive | `/agv3/cmd_vel` (from the safety stop) <- `/agv3/cmd_vel_nav` (from the navigator) |
| sensors | `/agv3/scan`, `/agv3/odom`, `/agv3/camera/image_raw` + `camera_info`, `/agv3/camera_down/image_raw` + `camera_info`, `/agv3/joint_states` |
| jack | `/agv3/jack/cmd` (std_msgs/Float64, lift height 0 .. 0.06 m); height = `lift_joint` in `/agv3/joint_states`; TF `agv3/lift_plate` |
| navigation | goal `/agv3/agv/goal_node` (Int32 tag id, -1 cancels), RViz goal `/agv3/goal_pose`, status `/agv3/agv/status` (JSON: state, goal, route, next, pose), route `/agv3/agv/route_viz` |
| fleet manager | battery `/agv3/battery_state` (sensor_msgs/BatteryState) |
| TF | `map -> agv3/odom -> agv3/base_footprint -> agv3/base_link -> agv3/camera_*`, `agv3/lidar_1`; detections `agv3/det_down_N`, `agv3/det_front_N` |
| shared | `/clock`, `/tf`, `/tf_static`, `map -> tag_N`, `/agv/graph` |

### Fleet manager (`fms_msgs`)
| Topic / service | Type | From -> to |
|---|---|---|
| `/fms/submit_task` | `srv/SubmitTask` | user / CLI -> dispatcher |
| `/fms/task_request` | `msg/Task` | user -> dispatcher (same, as a topic) |
| `/fms/bid_notice` | `msg/BidNotice` | dispatcher -> adapters |
| `/fms/bid_proposal` | `msg/BidProposal` | adapters -> dispatcher |
| `/fms/task_assignment` | `msg/TaskAssignment` | dispatcher -> adapters |
| `/fms/task_state` | `msg/TaskState` | dispatcher + adapters -> anyone |
| `/fms/robot_state` | `msg/RobotState` | adapters -> anyone (1 Hz) |

`msg/Task`: `id`, `type` (DELIVERY, PATROL, CHARGE, GOTO), `tags[]` (AprilTag ids), `loops`, `wait_s`, `priority`, `robot`
(optional fixed robot), `earliest_start`.

---

## 10. Tools: mapping, tag maps, drift check
* **Map a world with SLAM** (to design a tag grid for it): `ros2 launch agv_tag_nav agv01_mapping.launch.py`, drive with
  Gazebo's Teleop panel, then `src/agv_tag_nav/scripts/save_map.sh <name>`.
* **Make a tag grid**: `python3 src/agv_tag_nav/scripts/make_tag_ortho.py --map <map.yaml> --world-in <world.sdf> --name <name>`
  finds every aisle centre line, puts tags on the crossings, joins only adjacent crossings with lanes where the robot fits,
  adds the 5 charging stations and their dock tags (`charging_stations.py`, `add_dock_tags.py`), and writes the tag map,
  the world and the tag textures. Rebuild afterwards.
* **Drift check against Gazebo's ground truth**:
  `python3 src/agv_tag_nav/scripts/drift_check.py 1 301 --ns agv1` sends agv1 to tag 1 and back home and prints, per leg,
  the time, the route, the estimate-vs-truth error while driving and the stop error. Without goals it only watches.
* **Pallets**: `python3 src/agv_tag_nav/scripts/add_pallets.py --tag-map <tag map> --world <world.sdf> --textures <textures> --at 119 125 15`
  puts a pallet over each of these floor tags (replacing the ones it put before) and lists them in the tag map; the
  design (sizes, heights, tag ids) is at the top of the script. Rebuild afterwards.
* **Wheel meshes**: `python3 src/my_bot_description/scripts/make_part_meshes.py` (only after changing the wheel design).
* **Fleet folders**: `python3 src/agv_fleet/scripts/make_fleet.py` (after changing `fleet.yaml` or the stations).
* **Stop everything**: `src/agv_tag_nav/scripts/stop_all.sh`.

---

## 11. Measured results
All from the Gazebo simulation; errors against Gazebo's ground truth. Small samples, not long-run statistics.

### 11.1 Fleet navigation (5 AGVs, v_max 0.6 m/s, 2026-11-11)
Each robot drove from its dock to a tag and back home (`drift_check.py`):

| Robot | Trip | Time out / back (simulated s) | Stop error | Max estimate vs truth while driving |
|---|---|---|---|---|
| agv1 | dock 301 -> tag 1 -> 301 (25 m each way) | 135 / 129 | 1.7 cm | 3.6 cm |
| agv2 | 302 -> 172 -> 302 | 91 / 101 | 1.8 cm | 4.9 cm |
| agv3 | 303 -> 58 -> 303 | 130 / 110 | 1.8 cm | 5.3 cm |
| agv4 | 304 -> 151 -> 304 | 88 / 70 | 1.8 cm | 4.1 cm |
| agv5 | 305 -> 57 -> 305 (37 m each way) | 161 / 160 | 1.7 cm | 4.7 cm |
Mean estimate error while driving 0.4-1.0 cm, heading error below 4 deg. Before the speed-up (0.3 m/s, stop at every tag) the
same trips took about twice as long with the same accuracy.

### 11.2 Fleet manager (2026-11-11)
* All 5 adapters bid on every task within the window; with `quickest_finish` the nearest free robot won.
* Battery: agv3 started at 27 %. Each of its bids included charging first (predicted finish ~250 s later than the others),
  so it never won; the tasks went to robots with full batteries.
* Delivery, patrol, automatic return to the charger and charging to 100 % all completed.
* Prediction vs reality (simulated seconds from assignment to completion):

| Task | Robot | Actual | Predicted | Battery actual / predicted |
|---|---|---|---|---|
| patrol 99<->137 x2 | agv1 | 103.0 s | 63.7 s | 90.5 % / 93.7 % |
| delivery 128 -> 57 | agv4 | 129.7 s | 87.2 s | 88.0 % / 91.4 % |
| delivery 1 -> 165 | agv2 | 141.8 s | 98.0 s | 86.8 % / 90.3 % |

  The prediction is about 1.5 x optimistic: the planner assumes smooth motion through corners, the AGV stops, creeps and
  centres on the tag at every turn. Calibrating this is the next step.

### 11.3 Single AGV (earlier tests at 0.3 m/s)
Out and back over 29 m (tag 1 -> 253 -> 1): estimate vs truth mean 0.5 cm, max 4.7 cm, heading max 2.4 deg, stopped 1.8 and
1.9 cm from the goal tags.

---

## 12. Repository layout
```
ros2_agv/                              (colcon workspace)
├── README.md  START.md  STEP_BY_STEP.md  RUN.md  LICENSE  .gitignore
├── src/
│   ├── my_bot_description/            the AGV model (urdf/agv_01.urdf.xacro + parts/wheels.xacro), wheel meshes and the pallet (models/), warehouse worlds, tag textures, single-robot sim launch
│   ├── agv_tag_nav/                   AGV navigation: nodes, launch files, tag maps, RViz views, tools (scripts/)
│   ├── agv_fleet/                     the 5-AGV fleet: config/, robots/agv1..agv5/, launch/, rviz/, scripts/make_fleet.py, README.md
│   ├── agv_rviz_tools/                RViz plugin: one "agvN goal" button per robot
│   └── agv_fms/                       the fleet manager, README.md
│       ├── core/                      fms_utils, fms_traffic, fms_battery, fms_task (derived from Open-RMF) + NOTICE.md
│       ├── fms_msgs/                  messages and service
│       ├── fms_common/                tag graph + robot model library
│       ├── fms_fleet_adapter/         per-AGV adapter (bid, queue, execute)
│       ├── fms_dispatcher/            auction
│       ├── fms_battery_sim/           simulated battery
│       └── fms_bringup/               launch, config, fms_task / fms_status
```
Not in the repository: `build/`, `install/`, `log/` (colcon output) and `reference/` (local reference copies).

## 13. Troubleshooting
| Symptom | Fix |
|---|---|
| Gazebo opens but nothing moves | wait: the first start loads the world and downloads models; check `ros2 topic hz /agv1/scan` |
| `not localised yet (no tag seen)` | a robot must see a tag first; all robots start on their dock tags |
| robot waits with status `BLOCKED` | the lidar sees something in its corridor (another robot, a shelf) |
| two robots stuck nose to nose | they were sent along one lane in opposite directions; no traffic management yet: send one of them elsewhere |
| `fms_status` shows no robots | start `fms_bringup fms.launch.py` after the fleet is localised; check `ros2 topic echo /agv1/agv/status` |
| a task is `FAILED: no feasible bid` | every robot's battery is too low even after charging, or a tag id does not exist |
| simulation slow / stutters | it runs at ~0.75-0.9 x real time with 5 robots; lower `cam_hz` / image sizes in `agv_fleet/config/fleet.yaml`; make sure the discrete GPU is used |
| leftovers after a crash | `src/agv_tag_nav/scripts/stop_all.sh` |
| a new file is not found | `colcon build --symlink-install` again (new files and C++ need a rebuild) |

## 14. Known limits and roadmap
* **No traffic deconfliction yet.** Robots avoid each other only with the lidar safety stop; two robots meeting head-on on one
  lane wait for each other forever (or push each other and lose their position). Next: lane/tag reservation on the
  bidirectional graph using the core's traffic schedule / blockade.
* The time prediction is ~1.5 x optimistic (section 11.2); next: model the stop-and-centre behaviour at turns.
* The battery is simulated (and deliberately small). The jack's own energy is not in the battery model (it moves
  2 x 3 s per delivery; `tool_power` is a constant load and stays 0); its time is in the prediction.
* The jack lifts, but there is **no load model yet**: nothing is picked up at the pickup tag (no rack or tote in the world).
* With the jack the lidar sees only forward (183 deg): nothing beside or behind the robot is detected (section 4.1).
* Tasks are given by hand; a seeded random task generator for repeatable experiments is planned.
* The 2D lidar plane (0.21 m with the jack, 0.29 m without) does not see low obstacles; a robot needs a tag in view to start.
* Simulation only; nothing has been tried on a real robot.

Roadmap: (1) calibrate the time model, (2) task generator and experiment logging, (3) traffic deconfliction,
(4) racks / totes for the jack (drive under, lift, carry: attach with Gazebo's DetachableJoint).

## 15. Credits and licences
* This workspace: Apache License 2.0, see [LICENSE](LICENSE).
* `src/agv_fms/core/*`: **derived from [Open-RMF](https://github.com/open-rmf)** (`rmf_utils` 1.8.0, `rmf_traffic` 3.8.0,
  `rmf_battery` 0.5.0, `rmf_task` 2.10.0), Copyright (C) Open Source Robotics Foundation, Apache License 2.0; renamed and
  adapted, every file keeps its original header; changes listed in [src/agv_fms/core/NOTICE.md](src/agv_fms/core/NOTICE.md).
  `fms_traffic/thirdparty/fcl` is FCL 0.6 (BSD licence, its own LICENSE file), as bundled by Open-RMF.
* Warehouse, shelves, pallets and the charging station: Gazebo Fuel models (Tugbot warehouse, MovAi Tugbot-charging-station),
  downloaded at run time, under their own licences.
* AprilTag 36h11 detection: OpenCV `aruco` module.
