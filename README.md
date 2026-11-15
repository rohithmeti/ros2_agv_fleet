# ros2_agv_fleet - AprilTag AGVs, a 5-AGV warehouse fleet and a fleet manager (ROS 2 Humble + Gazebo Fortress)

Five jacking AGVs in a simulated warehouse, navigating only by **AprilTags on the floor**, run by a small **fleet manager**
(agv_fms): tasks are **auctioned** among the AGVs (each bids with a prediction of time and battery), a **traffic
scheduler** keeps them out of each other's way, and they **pick up and place pallets** with a lift plate (jack). Pallets
carry AprilTags too, so the system knows which pallet a robot picked up and logs where every pallet goes. A web
**dashboard** starts everything and runs the fleet from the browser.

**Demo video (2 min):**

https://github.com/user-attachments/assets/754519d2-ca86-47a8-ab36-ee76ee959eb8



 - Start all from the dashboard, pallet pick and place by five AGVs (auction, traffic scheduler, lift, carry, drop), seen in the dashboard, RViz and Gazebo.

![The five AGVs on their dock tags in front of their charging stations (Gazebo)](docs/media/fleet_charging_stations.png)
*The five AGVs (agv1-agv5) on their dock tags in front of their charging stations, in Gazebo.*

| Layer | What | Packages |
|---|---|---|
| 1. AGV navigation | one AGV drives tag to tag: two cameras + TF give its position, Dijkstra its route, a lidar safety stop protects it. No Nav2, no AMCL, no lidar map | `my_bot_description`, `agv_tag_nav` |
| 2. AGV fleet | five numbered, coloured AGVs with jacks, chargers and pallets in a 30 x 50 m warehouse | `agv_fleet`, `agv_rviz_tools` |
| 3. Fleet manager | auctions (time + battery), traffic scheduler, pallet registry, task generator, dashboard. Planning core **derived from Open-RMF** | `agv_fms/*` |

Everything runs in simulation on one computer; nothing has been run on a real robot yet.

**Documents:** this README (install, use, how it works) · [MANUAL_START.md](MANUAL_START.md) (start every part by hand,
one terminal each) · [DASHBOARD.md](DASHBOARD.md) (everything from the browser).

---

## Contents
1. [Prerequisites](#1-prerequisites) · 2. [Install and build](#2-install-and-build) · 3. [Quick start with the dashboard](#3-quick-start-with-the-dashboard)
4. [Using it](#4-using-it) · 5. [Where to change what](#5-where-to-change-what) · 6. [How it works](#6-how-it-works)
7. [Topics and messages](#7-topics-and-messages) · 8. [Tools](#8-tools) · 9. [Measured results](#9-measured-results)
10. [Repository layout](#10-repository-layout) · 11. [Troubleshooting](#11-troubleshooting) · 12. [Limits and roadmap](#12-limits-and-roadmap)
13. [Credits and licences](#13-credits-and-licences)

---

## 1. Prerequisites
* **Ubuntu 22.04** with **ROS 2 Humble** (`ros-humble-desktop`), see the [official install guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
* **Ignition Gazebo Fortress** (comes with `ros-humble-ros-gz`).
* A **GPU** is strongly recommended (Gazebo renders 10 cameras and 5 lidars). Tested on a laptop with an RTX 3060 Laptop
  GPU and 16 GB RAM. On a hybrid-graphics laptop use the discrete GPU (`system76-power graphics nvidia`,
  `prime-select nvidia`) and the performance power profile.
* **No internet needed:** every model and texture of the simulation is in the workspace (`src/my_bot_description/models`,
  including the Gazebo Fuel models the warehouse uses, see Credits). Nothing is downloaded at start.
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
#   slam-toolbox and nav2-map-server are only needed to map a new world (section 8)
#   no separate AprilTag library: the detector uses OpenCV's AprilTag 36h11 dictionary

# 2. the code (private repository: log in first, e.g. `gh auth login`)
git clone https://github.com/rohithmeti/ros2_agv_fleet.git ~/ros2_agv
cd ~/ros2_agv

# 3. build (first build 2-5 minutes)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```
In **every new terminal**: `source ~/ros2_agv/install/setup.bash`.
With `--symlink-install`, edits to Python / launch / YAML / RViz files apply on the next start; **new files and C++ changes
need a rebuild**; after changing a message in `fms_msgs`, rebuild everything that uses it:
`colcon build --symlink-install --packages-above fms_msgs`.
Optional: `sudo rosdep init; rosdep update; rosdep install --from-paths src --ignore-src -y`.

## 3. Quick start with the dashboard
```bash
ros2 launch fms_bringup dashboard.launch.py          # open http://localhost:8080
```
1. **Start all** (System bar at the top). The parts start in order - simulator, navigation, traffic scheduler, pallet
   registry, fleet adapters, dispatcher - and turn green (about 2 minutes). Click a part's name to see its log.
2. **Tasks -> Pallets -> Move all to "Move to"**: all 11 pallets are carried to their default places - the five on the top row
   (tags 271-274, 276) into the **north drop block**, the six in the **exit corner** (near tag 7) into the **centre drop block**
   (both 2 x 3 blocks of marked places, see 4.2). Watch the **Auctions** (every robot's bid, the winner), the **Robots** table
   (MOVING, WAIT_TRAFFIC, LIFTING, LOWERING, the pallet on board) and the map (routes, pallets riding on robots).
3. **All back home** puts them back. Single tasks, patrols and a random task generator are in the other tabs.
4. **Stop all** when done.

If something does not start: the part's light turns red - click its name for the log. More: [DASHBOARD.md](DASHBOARD.md).
Without the dashboard, one terminal per part: [MANUAL_START.md](MANUAL_START.md). Short form in two terminals:
```bash
ros2 launch agv_fleet fleet.launch.py               # simulator + navigation + RViz
ros2 launch fms_bringup fms.launch.py               # fleet manager + dashboard (after the robots are localised)
```

---

## 4. Using it
### 4.1 Tasks from the terminal
| Task | Command | The robot |
|---|---|---|
| pallet move | `ros2 run fms_bringup fms_task pallet pallet_1 [TAG]` | goes under the pallet, lifts it, carries it to TAG (default: its drop place), lowers it |
| delivery | `ros2 run fms_bringup fms_task delivery 128 57 --wait 3` | drive to 128, jack up, wait, drive to 57, jack down, wait |
| patrol | `ros2 run fms_bringup fms_task patrol 99 137 --loops 2` | 99 -> 137 -> 99 -> 137 |
| go to | `ros2 run fms_bringup fms_task goto 57` | drive to tag 57 |
| charge | `ros2 run fms_bringup fms_task charge --robot agv2` | drive to its charger, charge to `recharge_soc` |
Options: `--robot agvN` (only that robot may take it), `--high` (priority), `--id NAME`.
Many tasks: `ros2 run fms_bringup fms_task_generator --pallets default` (all pallets to their drop places; `--pallets home`
back) or `--count 10 --interval 20 --kinds delivery,patrol --seed 1` (random, repeatable). Status: `ros2 run fms_bringup fms_status`.

### 4.2 Pallets and pallet zones
Pallets stand on **marked places** grouped in **zones**, like the floor marking of a real warehouse: every place has an
AprilTag in its centre and a square of **yellow-black floor tape** around it - the warehouse's own tape (the texture of
its taped areas). The three drop zones are the warehouse's **taped areas** (4.3 x 4.55 m, yellow-black border); the two
pick-up rows get a border of the same tape. A place is a dead end with one straight lane to the lane line in front of it,
so a robot always drives straight in, facing the pallet's leg tags.

| Zone | Places (tag ids) | Where |
|---|---|---|
| `pickup_north` | 271 272 273 274 276 | the top row (y 24), entered from the south |
| `drop_west` | 531 532 533 / 536 537 538 | taped area x -7.07 .. -2.77, y 11.04 .. 15.6: 3 x 2 places, x -6 / -4.8 / -3.6, y 13.95 / 12.65 (the five top-row pallets go here) |
| `drop_east` | 541 542 209 / 545 546 547 | taped area x 2.81 .. 7.11, y 11.04 .. 15.6: 3 x 2 places, x 3.6 / 4.8 / 6, y 13.95 / 12.65 (free places) |
| `exit_pickup` | 509 510 7 511 512 513 | one row along the south wall in the exit corner, x 7.6 - 13.6, east of the big rack |
| `drop_centre` | 518 1 519 / 522 523 524 | taped area at the warehouse centre, x -2.15 .. 2.15, y -2.275 .. 2.275: 3 x 2 places, x -1.2 / 0 / 1.2, y 0.65 / -0.65 |
Places are 1.2 m apart in a row and 1.3 m between rows (a pallet stand is 0.82 m), each in a 1.1 m tape square. The boxes
and the cart that stood in the taped areas were removed.

| Pallet | Home tag (start) | Default drop | Leg tags |
|---|---|---|---|
| pallet_1 .. pallet_5 | 271, 272, 273, 274, 276 (top row) | 531, 532, 533, 536, 537 (drop_west) | 401/402 .. 409/410 |
| pallet_6 | 7 (exit corner) | 518 (drop_centre) | 411 / 412 |
| pallet_7 .. pallet_11 | 509, 510, 511, 512, 513 (exit corner) | 1, 519, 522, 523, 524 (drop_centre) | 413/414 .. 421/422 |
Every simulation starts with the pallets on their home tags. A move is checked first (pallet standing, target free), every
pick-up is checked against the pallet's own AprilTags, and every pick-up and drop is logged to `~/.ros/fms_pallet_log.csv`.
The robot **docks on the leg tags**: on the way in its front camera sees the two leg tags, the navigator computes the
pallet's real centre and axis from them and drives in along that line, so a pallet standing a few cm or degrees off its
place is still picked up square (log line `dock on pallet legs 413/414: centre ... cm from tag 509, axis ... deg`).

### 4.3 One robot directly, and RViz
* RViz: `ros2 launch agv_fleet rviz.launch.py` (buttons **agv1 goal ... agv5 goal**: pick one, click a tag);
  `view:=showcase` adds lidar, TF frames and every robot's camera with the TF overlay.
* Terminal: `ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"` (`-1` cancels);
  jack: `ros2 topic pub --once /agv3/jack/cmd std_msgs/msg/Float64 "{data: 0.06}"` (`0.0` = down).
* A single AGV without the fleet: `ros2 launch agv_tag_nav agv01_navigation.launch.py` (starts on tag 1, a place of `drop_centre`).

## 5. Where to change what
| To change | Edit | Then |
|---|---|---|
| pallets: where they stand, approach direction, default drop | `src/agv_fleet/config/pallets.yaml` | `python3 src/agv_fleet/scripts/place_pallets.py`, rebuild |
| pallet zones: marked places (blocks of cells), their lane lines, objects to clear; extra tag columns (`tag_columns`) | `src/agv_fleet/config/pallet_zones.yaml` | the same `place_pallets.py` (it also checks the tag graph and the zones' clearance to every obstacle), rebuild |
| robots (number, names), sensor rates, world, jack on/off | `src/agv_fleet/config/fleet.yaml` | `python3 src/agv_fleet/scripts/make_fleet.py`, rebuild |
| charging stations | `src/agv_fleet/config/charging_stations.yaml` | see `src/agv_fleet/README.md` |
| fleet manager: speeds, battery, auction rule, traffic, jack timing, start battery | `src/agv_fms/fms_bringup/config/fms.yaml` | restart the fleet manager |
| the robot itself | `src/my_bot_description/urdf/agv_01.urdf.xacro` (+ `urdf/parts/wheels.xacro`) | `make_fleet.py`, rebuild |
| navigation behaviour (speeds, centring) | parameters at the top of `src/agv_tag_nav/agv_tag_nav/tag_navigator.py` | restart navigation |

---

## 6. How it works
### 6.1 The AGV
`agv_01`: 0.60 x 0.515 m differential drive (two 0.20 m drive wheels, four swivel casters), a **front camera** (80 deg)
and a **down camera** under the chassis (140 deg, 7 cm above the floor), a 2D lidar, and a **jack**: lift plate 0.40 x 0.36 m,
**60 mm stroke in 3 s** (prismatic `lift_joint`, command `/agvN/jack/cmd`). The plate covers the top, so the lidar sits in
the nose and looks **forward (183 deg)**, like on warehouse "latent lifting" AGVs. One parametric model
(`urdf/agv_01.urdf.xacro`, arguments `ns`, `body_rgba`, `number`, sensor rates and sizes, `jack`, `casters`) is used for
every robot; each robot's number is drawn on its lift plate.

Physics, measured on a test drive against Gazebo's ground truth: a 4 mm wide contact band on each drive wheel (a wide
cylinder touches on its inner edge and made turns 9 % too fast; now -0.8 %) and frictionless caster contacts (no drag, no
jitter: roll/pitch/height change < 0.03 mm, each drive wheel carries 78-83 N). Gazebo's drive limits the acceleration
(0.8 m/s^2 up, 1.0 m/s^2 braking). The jack holds its position under load (velocity-mode controller); its lower end stop
is 30 mm below the working range so a plate can never rest on it (the physics engine would switch the drive off).

### 6.2 The warehouse, tags and pallets
The Gazebo "Tugbot" warehouse (30 x 50 m) with **332 AprilTags** (36h11, 0.20 m) on the floor - the orthogonal grid
along the aisle centre lines, 15 in the charging area (dock tags 301-305 and the "dock spine" 282-291), the pallet
zones' tags (509-549) and two extra tag columns at x -1.2 / 1.2 between the centre and the top row (551-559, 571-579) -
joined by **492
lanes**, all usable in both directions, never diagonal, never through a rack. The tag table is
`src/agv_tag_nav/config/tag_map_warehouse_ortho.yaml`; the world and the table are written by the same scripts, so they agree.

**Pallet:** an EPAL 6 half pallet (800 x 600 x 144 mm, 9.5 kg) on a steel stand with four legs (0.82 x 0.82 m,
26.5 kg). The free width between the legs is 0.74 m in both directions, so an AGV (0.515 m, safety corridor 0.615 m) drives
under it from any side and turns underneath. The jack (raised 60 mm) lifts the legs 35 mm off the floor; the pallet rides
on the plate by friction (slip < 0.1 mm at full acceleration, braking and turning). Two **AprilTags (0.10 m)** on the
legs facing the approaching robot are the pallet's identity.

**Render-optimised world:** Gazebo Fortress renders every lidar scan and camera image inside the simulation loop, and
that time grows with the number of separate visuals (1027 in the edited world: 332 tag planes, 539 pallet boxes, 156 tape
pieces). With 15 sensors this froze the simulation ~0.2 s every ~0.37 s (real-time factor 0.55). The simulation therefore
loads `worlds/warehouse_ortho_merged.sdf` (`sim_world` in `fleet.yaml`), written by
`src/agv_tag_nav/scripts/optimize_world.py` from `warehouse_ortho.sdf` (the world the tools edit): the floor tags merged
into one mesh per 8 x 8 m with a texture atlas, one mesh per pallet, one tape mesh per zone - 92 visuals, meshes and
textures in `models/agv_merged/`. `place_pallets.py` runs it after every change.

### 6.3 Navigation (one AGV, package `agv_tag_nav`)
| Node | Job |
|---|---|
| `tag_map_node` | publishes every tag's pose (`map -> tag_N`) and the graph for RViz |
| `tag_detector` | finds tags in both cameras (OpenCV, `solvePnP`) -> TF `camera -> det_<cam>_<id>`; floor tags 0.20 m, pallet leg tags (401-499) 0.10 m; zone floor tags start at 501 |
| `tag_localizer` | `T_map_base = T_map_tag * inverse(T_base_tag)` -> TF `map -> odom`; the down camera's fix is exact and always used, the front camera's within 2.5 m at 50 %, vertical tags (pallets, chargers) ignored |
| `tag_navigator` | route (Dijkstra, or the route the fleet manager commands) -> drive tag to tag: turn on the spot, drive the lane, centre on the tag with the down camera (2 cm); straight-run tags are driven over without stopping; up to 0.6 m/s. Into a pallet: docks on the pallet's two leg tags (front camera) - drives the pallet's own centre line to its centre |
| `safety_stop` | lidar against the real footprint: slows and stops in the corridor ahead, blocks turns into obstacles, caps the speed, stops the wheels when the commands stop or the node exits |
A tag only encodes its id; its position comes from the tag table. Frames: `map -> agvN/odom -> agvN/base_footprint ->
agvN/base_link -> agvN/camera_*`, detections `agvN/det_front_N`, `agvN/det_down_N`.

### 6.4 Fleet manager (package group `agv_fms`)
```
            tasks (CLI, generator, dashboard, pallet moves)
                              │
                     ┌────────▼────────┐  bid notice   ┌──────────────────────┐   reserve path   ┌──────────────────┐
                     │   dispatcher    │──────────────►│ fleet adapter (×5)   │─────────────────►│ traffic scheduler│
                     │   (auction)     │◄──────────────│ bid: time + battery  │◄─────────────────│ (blockade        │
                     │                 │ bid proposals │ queue, steps, jack   │  granted tags    │  moderator)      │
                     └─────────────────┘  assignment ─►└──┬────────────▲──────┘                  └──────────────────┘
                                                route of  │            │ status, pose     jack events
                                                granted   ▼            │                      │
                                                tags   AGV navigation ─┘            ┌─────────▼─────────┐
                                                                                    │  pallet registry  │ ◄─ move requests
                                                                                    └───────────────────┘
```
* **Bid.** Each AGV's fleet adapter predicts with the task planner (from Open-RMF's `rmf_task`) what a new task costs
  *this* robot: from where it is (or will be after its current task), with its battery and queue; it inserts a charging
  stop if the battery would drop below 20 %. Travel times come from the route planner on the bidirectional tag graph
  (`rmf_traffic`), battery use from motion and power models (`rmf_battery`).
* **Auction.** The dispatcher announces each task, collects the bids (all robots, or 2 s) and gives the task to the best
  one (default: earliest predicted finish). The bid table is printed for every task.
* **Traffic.** For every trip the adapter reserves its tag path with the traffic scheduler (the core's blockade
  moderator) and asks for 4 tags ahead; the scheduler grants only conflict-free stretches, so two robots never use the
  same lane or tag at once - one waits (`WAIT_TRAFFIC`) until the other has passed, and the moderator avoids gridlocks. A
  robot that waits too long for a tag (a parked robot) re-routes around it; a robot carrying a pallet never routes through
  a tag with another pallet on it.
* **Following.** The moderator (as in Open-RMF) lets a robot follow another one up to the tag that one stands on and
  leaves the spacing to the robots. The adapter therefore sends its navigator only up to the last granted tag that is
  `follow_gap` (1.6 m, centre to centre) behind any robot on its path ahead, so a follower stops and waits on a tag
  (`WAIT_TRAFFIC`) instead of being stopped by its lidar. Robots that are only near a tag of its path (turning off it,
  crossing) count only if their number is lower, so two robots never wait for each other.
* **Spreading routes.** Every tag another robot has reserved costs `congestion_cost` (0.8 m) extra when a robot plans,
  so robots take a parallel aisle when one is about as short instead of queueing on the same lane.
* **Footprint with a pallet.** Carrying a pallet (0.82 m square) a robot reserves with `traffic_radius_loaded` (0.60 m
  instead of 0.45 m), keeps `pallet_keep_out` away from standing pallets, and its safety stop uses the pallet as the
  footprint: a corridor as wide as the pallet, the pallet's sweep when turning, turns at most 0.4 rad/s with gentle
  acceleration, its own four legs ignored. An empty robot drives under a standing pallet to pick it up; a loaded one never
  gets close to one. Pallets can only be moved to pallet places (a pallet on a lane would block every loaded robot).
* **Obstacles.** When the lidar keeps a robot stopped for `obstacle_reroute_after` (4 s) and it is not a fleet robot, the
  adapter puts the obstacle on the map (robot pose + heading x the measured distance), finds the tag or lane of the graph
  it is on, blocks that tag / lane for `obstacle_block_time` (60 s), tells every adapter (`/fms/blocked`) and re-plans from
  its last tag around it (the navigator backs off up to 0.3 m when the turn is blocked). With no other way it waits. A
  robot stuck longer than `stuck_release_after` (20 s) keeps only the lane it is on, so the others get past.
* **Pallet slip.** Anything the lidar sees inside the carried pallet's own square can only be one of its legs out of
  place: the pallet slid on the plate. The robot stops, puts it down where it is (the registry records it there) and the
  task fails with that reason, instead of standing BLOCKED.
* **Execution.** A delivery = go to pickup, **lift**, wait, go to drop-off, **lower**, wait; patrol, go-to and charge are
  similar. After its last task a robot goes back to its charger (new work interrupts that). A simulated battery drains
  with the same power model and charges on the dock.
* **Pallets.** The pallet registry starts with every pallet on its home tag and follows the jack events: *lifted at tag T*
  -> the pallet on T is now on that robot (checked against the leg tags its front camera saw on the way in: "identified by
  leg tags [405, 406]"), *lowered at T* -> it stands on T. Every robot camera that sees a leg tag updates that pallet's
  "last seen" position. Moves are validated (pallet standing, target free) and sent as deliveries. Log: terminal,
  `/fms/pallet_events`, `~/.ros/fms_pallet_log.csv`.

The four core libraries (`src/agv_fms/core`: `fms_utils`, `fms_traffic`, `fms_battery`, `fms_task`) are Open-RMF's
`rmf_utils`, `rmf_traffic`, `rmf_battery`, `rmf_task`, renamed and adapted ([NOTICE](src/agv_fms/core/NOTICE.md)).
Package details: [src/agv_fms/README.md](src/agv_fms/README.md).

## 7. Topics and messages
| | |
|---|---|
| per AGV (agv3) | `/agv3/cmd_vel`, `/agv3/scan`, `/agv3/odom`, `/agv3/camera/image_raw`, `/agv3/camera_down/image_raw`, `/agv3/joint_states`, `/agv3/jack/cmd`, `/agv3/agv/goal_node`, `/agv3/agv/route_cmd`, `/agv3/agv/status`, `/agv3/agv/tag_detections`, `/agv3/battery_state` |
| tasks | `/fms/submit_task` (srv), `/fms/task_request`, `/fms/bid_notice`, `/fms/bid_proposal`, `/fms/task_assignment`, `/fms/task_state`, `/fms/robot_state` |
| traffic | `/fms/traffic/reservation`, `/fms/traffic/checkpoint`, `/fms/traffic/assignment` |
| pallets | `/fms/pallets` (latched), `/fms/pallet_events`, `/fms/jack_event`, `/fms/move_pallet` (srv) |
Message definitions: `src/agv_fms/fms_msgs/msg/` and `srv/` (each file is commented).

## 8. Tools
* **Pallets and zones:** `python3 src/agv_fleet/scripts/place_pallets.py` (from `config/pallet_zones.yaml` and
  `config/pallets.yaml`; zones: `src/agv_tag_nav/scripts/make_pallet_zones.py`, pallet design and checks:
  `src/agv_tag_nav/scripts/add_pallets.py`).
* **Tag graph check:** `python3 src/agv_tag_nav/scripts/check_graph.py --tag-map <tag map> [--plot x0 x1 y0 y1 out.png]` -
  every tag reachable, lanes axis-parallel, no lane over a tag or crossing another without a tag, tags >= 0.5 m apart, and
  with a pallet on every place: a carried pallet on any other lane keeps 0.15 m (lane >= 0.56 m from a stand), a pallet
  turning on a tag keeps 0.15 m (tag >= 0.73 m from a stand), places further apart than `pallet_keep_out`
  (`place_pallets.py` runs it and stops on an error).
* **Clearance check** of every tag and lane against the world's collision geometry (racks, walls, boxes):
  `python3 src/agv_tag_nav/scripts/check_clearance.py --world <world.sdf> --tag-map <tag map> [--plot x0 x1 y0 y1 out.png]`
  (`place_pallets.py` runs it for the zones). Limits: 0.56 m beside a lane (a carried pallet is 0.41 m wide each side +
  0.15 m), 0.73 m around a turn tag (a turning pallet sweeps 0.58 m + 0.15 m). `--slam <map.yaml>` adds the SLAM map as
  information (the warehouse SLAM map is about 0.4 m off at the south wall, so it never fails the check).
* **Render-optimised world:** `python3 src/agv_tag_nav/scripts/optimize_world.py --world src/my_bot_description/worlds/warehouse_ortho.sdf
  --out src/my_bot_description/worlds/warehouse_ortho_merged.sdf --models src/my_bot_description/models` (section 6.2).
* **Fleet folders:** `python3 src/agv_fleet/scripts/make_fleet.py`.
* **Drift check against Gazebo's ground truth:** `python3 src/agv_tag_nav/scripts/drift_check.py 1 301 --ns agv1`.
* **Map a new world** with SLAM: `ros2 launch agv_tag_nav agv01_mapping.launch.py`, then `src/agv_tag_nav/scripts/save_map.sh <name>`;
  **tag grid** for it: `python3 src/agv_tag_nav/scripts/make_tag_ortho.py --map <map.yaml> --world-in <world.sdf> --name <name>`.
* **Wheel meshes:** `python3 src/my_bot_description/scripts/make_part_meshes.py`.
* **Stop everything:** `src/agv_tag_nav/scripts/stop_all.sh`.

## 9. Measured results
All in the Gazebo simulation, against Gazebo's ground truth; small samples, not long-run statistics.
* **Navigation** (5 AGVs, 0.6 m/s, out and back from their docks, 12-37 m each way): stop error 1.6-1.8 cm, position
  estimate vs truth max 3.6-5.3 cm (mean 0.4-1.0 cm), heading error < 4 deg.
* **Auction and battery:** all 5 robots bid on every task; a robot at 27 % battery always bid with a charging stop first
  (about 250 s later) and never won.
* **Traffic:** agv1 (to its dock) and agv2 (from its dock) needed the same tags in opposite directions, on the single-lane
  dock spine too: agv2 was held at tag 89 until agv1 had passed, both arrived (35 s and 40 s, predicted 29 s and 31 s).
  Eight random tasks on five robots: 8/8 completed, 0 gridlocks, 1 re-route, actual/predicted time 1.21 on average.
* **Jack:** 0 -> 60 mm in 2.90 s, down in 2.95 s; a pallet moved 119 -> 121 ended exactly on tag 121 (ground truth),
  no safety stop on the way.
* **Robot model:** odometry error in a 360 deg turn -0.8 % (before: -8.8 %), L course 7 mm (before: 92 mm).
* **Pallet rounds** (all 11 pallets moved by the 5 AGVs, one move every 15 s; position and angle of every pallet against
  Gazebo's ground truth, angle = deviation from square to the lanes):

  | Round | Moves | Completed | Pallet off its place's tag | Angle | Lidar stops / slips / stuck |
  |---|---|---|---|---|---|
  | all to their drop places (round 2) | 11 | 11 | 0.0 - 0.8 cm | <= 1.7 deg | - / 0 / 0 |
  | all to their drop places (round 3) | 11 | 11 | 0.0 - 1.3 cm | <= 1.6 deg | 0 / 0 / 0 |
  | all to their drop places, faster turns (round 5) | 11 | 11 | 0.0 - 0.7 cm | <= 2.0 deg | 0 / 0 / 0 |

  Every pick-up was identified by the pallet's two leg tags. Docking on the leg tags (round 5): pallet axis 88.2 - 90.0 deg,
  robot 2.5 - 3.9 cm from the pallet centre. Routes spread over parallel aisles: the first three robots to the top row
  took three different aisles (before: all five queued on the same lane).
* **Obstacle:** a 0.4 m box put on lane 185-198 of agv4's route: agv4 stopped 0.52 m before it, located it on that lane,
  blocked the lane and re-routed from its last tag; it arrived in 121 s (80 s predicted for the blocked straight route).
* **Pallet slip** (the pallet turned 30 deg on the plate in Gazebo while carried): detected in about 1.5 s, the robot
  stopped, put the pallet down and the task failed with that reason (the pallet had fallen off; it was recorded at the
  tag where the robot stopped, ~1 m away).
* **Pallet moves to a lane tag** and to a taken place are rejected (logged with the reason).
* **Offline:** the whole simulation starts with an empty Gazebo Fuel cache (nothing downloaded).
* **Simulation smoothness** (5 AGVs, 15 sensors, wall-time gaps between simulation steps): edited world 1027 visuals:
  real-time factor 0.55, a 0.18-0.21 s freeze every 0.37 s, 50 % of the time frozen; merged world 92 visuals: real-time
  factor 0.97-0.98, 1 % frozen, no fixed rhythm, also with all AGVs driving. Tag poses in the down cameras the same as with
  separate tags (< 1 mm); a round of all 11 pallets to their drops and back home: 11/11 + 11/11, every pallet 0.0-0.8 cm
  from its tag (drops) and 0.0-0.9 cm (home).

## 10. Repository layout
```
ros2_agv/                          colcon workspace
├── README.md  MANUAL_START.md  DASHBOARD.md  LICENSE  docs/media/
└── src/
    ├── my_bot_description/        the robot (urdf/agv_01.urdf.xacro, urdf/parts/wheels.xacro), meshes and pallet model
    │                              (models/), warehouse worlds (worlds/), tag textures, single-robot launch
    ├── agv_tag_nav/               navigation nodes (agv_tag_nav/), launch/, tag maps (config/), RViz views, tools (scripts/)
    ├── agv_fleet/                 the fleet: config/ (fleet.yaml, pallets.yaml, charging_stations.yaml), robots/agv1..5/
    │                              (generated), launch/ (fleet_sim, fleet_nav, fleet, rviz, robot), rviz/, scripts/
    ├── agv_rviz_tools/            RViz plugin: one "agvN goal" button per robot
    └── agv_fms/                   the fleet manager
        ├── core/                  fms_utils, fms_traffic, fms_battery, fms_task (derived from Open-RMF) + NOTICE.md
        ├── fms_msgs/              messages and services
        ├── fms_common/            tag graph + robot model (C++ library)
        ├── fms_fleet_adapter/     one per AGV: bid, queue, traffic, drive, jack (C++)
        ├── fms_dispatcher/        auctions (C++)
        ├── fms_traffic_manager/   traffic scheduler (C++)
        ├── fms_battery_sim/       simulated battery (C++)
        ├── fms_pallet_registry/   pallet locations, identity, log, moves (Python)
        ├── fms_dashboard/         web dashboard (Python + one HTML page)
        └── fms_bringup/           launch files, config/fms.yaml, fms_task, fms_status, fms_task_generator
```
Not in the repository: `build/`, `install/`, `log/` (colcon output).

## 11. Troubleshooting
| Symptom | Fix |
|---|---|
| Gazebo opens but nothing moves | the first start loads the world and downloads models; check `ros2 topic hz /agv1/scan` |
| `not localised yet` | a robot must see a tag first; all robots start on their dock tags |
| robot in `BLOCKED` | its lidar sees something in its corridor; after 4 s it re-routes around it (log `obstacle ... re-routing`) |
| task `FAILED: the carried pallet slipped` | the pallet slid on the lift plate; it was put down where the robot stood - move it again from there |
| move rejected `not a pallet place` | pallets can only go to the places of the pallet zones or a pallet's home tag |
| robot in `WAIT_TRAFFIC` for long | another robot holds its next tags; it re-routes after 12 s if it can |
| a part dies with `malloc()` / strange errors | a message changed and not everything was rebuilt: `colcon build --symlink-install --packages-above fms_msgs` |
| task `FAILED: no feasible bid` | battery too low even after charging, or a tag does not exist |
| simulation jerky / slow | the merged world must be loaded (`sim_world` in `fleet.yaml`, re-run `place_pallets.py` after editing the world); performance power profile and discrete GPU; fewer cameras (`fleet.yaml`), dashboard cameras off |
| leftovers after a crash | `src/agv_tag_nav/scripts/stop_all.sh` |

## 12. Limits and roadmap
* The lidar (with the jack) sees only forward: nothing beside or behind a turning robot is detected.
* A pallet that slips or falls off the plate is detected within about 1.5 s (its front legs are no longer at the plate's
  corners); it is recorded at the tag where the robot stopped, up to ~1 m from where it really lies.
* The battery is simulated (deliberately small, 0.5 Ah, so charging shows up within minutes); the jack's energy is not modelled.
* Time predictions are 10-35 % optimistic (the AGV stops and centres at every turn).
* Simulation only.

Next: pallet size in traffic and planning, calibrated time model, real robots.

## 13. Credits and licences
* This workspace: Apache License 2.0, see [LICENSE](LICENSE).
* `src/agv_fms/core/*`: **derived from [Open-RMF](https://github.com/open-rmf)** (`rmf_utils` 1.8.0, `rmf_traffic` 3.8.0,
  `rmf_battery` 0.5.0, `rmf_task` 2.10.0), Copyright (C) Open Source Robotics Foundation, Apache License 2.0; renamed and
  adapted, every file keeps its original header; changes in [src/agv_fms/core/NOTICE.md](src/agv_fms/core/NOTICE.md).
  `fms_traffic/thirdparty/fcl` is FCL 0.6 (BSD licence), as bundled by Open-RMF.
* **Third-party models (not covered by the Apache-2.0 licence above)**, copied from Gazebo Fuel into
  `src/my_bot_description/models/` so the simulation runs offline; each folder has a `SOURCE.md` with origin and licence:

  | Folder | Fuel model | Licence |
  |---|---|---|
  | `warehouse` | OpenRobotics/Warehouse | CC BY-NC-ND 4.0 |
  | `shelf` | MovAi/shelf | CC BY-NC 4.0 |
  | `shelf_big`, `pallet_box_mobile`, `cart_model_2`, `tugbot_charging_station`, `tugbot`, `movai_pallet` | MovAi/shelf_big, pallet_box_mobile, cart_model_2, Tugbot-charging-station, Tugbot, pallet | CC BY-NC-ND 4.0 |

  They are **for non-commercial use only** and are unchanged, except that `pallet_box_mobile` and `movai_pallet` point
  their mesh paths to the local copies instead of Fuel (a technical modification, CC 4.0 section 2(a)(4)). The floor tape
  of the pallet places uses the warehouse's own tape image unchanged: small meshes (`agv_tags/meshes/tape_*.dae`) repeat it.
* Pallet size: EPAL 6 half pallet (https://www.epal-pallets.org/eu-en/load-carriers/epal-6-half-pallet).
* AprilTag 36h11 detection: OpenCV `aruco` module.
