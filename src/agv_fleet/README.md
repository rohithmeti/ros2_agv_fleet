# agv_fleet - five AGVs in the warehouse

Five copies of the AGV, each with its **own folder**: its model (URDF), its identity (number, colour, charging station), its
navigation parameters and its own launch file. Every robot has its own **topic namespace** and **TF frame prefix**, and starts
**on its own dock tag, in front of its own charging station**.

```
src/
├── my_bot_description/        the AGV design (urdf/agv_01.urdf.xacro, one parametric model) + wheel meshes + pallet + the warehouse worlds + tag textures
├── agv_tag_nav/               the navigation programs (tag_detector, tag_localizer, tag_navigator, safety_stop) + tag maps + tools
├── agv_rviz_tools/            RViz plugin: the per-robot goal buttons ("agv3 goal")
└── agv_fleet/                 THIS package: the fleet
    ├── config/
    │   ├── fleet.yaml               world, tag map, sensor settings, jack on/off, list of robots
    │   ├── charging_stations.yaml   5 stations: pose, owner robot, dock tag
    │   ├── pallet_zones.yaml        the marked pallet places (zones): cells, lane lines, objects to clear
    │   └── pallets.yaml             the pallets: home tag, approach direction, default drop place
    ├── robots/
    │   ├── agv1/  agv1.urdf.xacro  agv1.urdf  robot.yaml  nav_params.yaml  agv1.launch.py
    │   ├── agv2/  ...
    │   ├── agv3/  ...
    │   ├── agv4/  ...
    │   └── agv5/  ...
    ├── launch/
    │   ├── fleet.launch.py          EVERYTHING: world + all robots + all navigation stacks + RViz
    │   ├── fleet_sim.launch.py      world + all robots (no navigation)
    │   ├── fleet_nav.launch.py      navigation for all robots (simulator already running)
    │   ├── robot.launch.py          ONE robot (used by every robots/<name>/<name>.launch.py)
    │   ├── tag_map.launch.py        the shared tag map alone
    │   └── rviz.launch.py           RViz (view:=showcase: lidar, TF, cameras)
    ├── rviz/                        fleet.rviz, fleet_showcase.rviz
    └── scripts/
        ├── make_fleet.py            writes robots/<name>/ from config/
        └── place_pallets.py         makes the zones (pallet_zones.yaml), checks their clearance, puts the pallets in
```

## One robot's folder (`robots/agv3/`)
| File | What it is |
|---|---|
| `agv3.urdf.xacro` | agv3's model: the common AGV design with agv3's namespace, colour (blue) and number (3). Short, readable |
| `agv3.urdf` | the same, fully expanded: what Gazebo and RViz actually get (generated, read-only view) |
| `robot.yaml` | identity: number, colour, its charging station, its **dock tag (303)**, its start pose (on the dock tag, facing the station), its topics and frames |
| `nav_params.yaml` | parameters of agv3's navigation nodes (namespace `/agv3`): frames `agv3/...`, footprint, speeds |
| `agv3.launch.py` | start agv3 alone: spawn it into the running world and start its navigation |

The **navigation programs are shared** (package `agv_tag_nav`): every robot runs its own copy of the four nodes, made "its own" by `nav_params.yaml`. That is the usual ROS way: one program, many configured instances.

## The five robots
| Robot | Number / colour | Charging station | Dock tag = start tag | Start (x, y), facing the station |
|---|---|---|---|---|
| agv1 | 1, black (the standard AGV) | charging_station (the warehouse's original) | 301 | (14.0, −10.6) |
| agv2 | 2, red | charging_station_2 | 302 | (14.0, −8.6) |
| agv3 | 3, blue | charging_station_3 | 303 | (14.0, −6.6) |
| agv4 | 4, green | charging_station_4 | 304 | (14.0, −4.6) |
| agv5 | 5, orange | charging_station_5 | 305 | (14.0, −12.6) |

The stations stand in a row along the east wall, 2 m apart (the original Fuel model, copied). Each dock tag is 0.7 m in front of its station, on a short lane from a "dock spine" (a vertical lane at x = 13) that is joined to the rest of the tag graph, so every robot can be sent home like to any other tag.
The number is drawn as a white seven-segment digit on the top cover (real geometry, so it shows in Gazebo and RViz).

## Jack (`jack: true` in `config/fleet.yaml`)
Every robot is a jacking AGV: a lift plate (0.40 x 0.36 m) on the top cover, stroke 60 mm in 3 s.
```bash
ros2 topic pub --once /agv3/jack/cmd std_msgs/msg/Float64 "{data: 0.06}"     # up; 0.0 = down (send 0 .. 0.06 only)
ros2 topic echo --once /agv3/joint_states                                    # lift_joint = height [m]
```
The fleet manager uses it in deliveries (up at the pickup tag, down at the dropoff tag). With the jack the lidar sits in
the nose of the chassis and sees 183 deg forward (nothing beside or behind the robot), the number is on the plate and
the e-stop button in front of it. `jack: false` + `make_fleet.py` gives the robots without jack and with the 360 deg
lidar on top again. Details and measurements: top-level README, section 4.1.

## Pallets
Eleven pallets (an EPAL 6 half pallet, 800 x 600 mm, on a stand with four legs) are defined in **`config/pallets.yaml`**:
pallet_1..pallet_5 on tags 271, 272, 273, 274, 276 (default drops 531, 532, 533, 536, 537: drop_west) and
pallet_6..pallet_11 in the exit corner on 7, 509, 510, 511, 512, 513 (default drops 518, 1, 519, 522, 523, 524: drop_centre).
The marked places (a square of the warehouse's yellow-black tape per place, a tag in each place, one lane in; the drop zones
lie in the warehouse's own taped areas) are defined in **`config/pallet_zones.yaml`**. Change these files and run
`python3 scripts/place_pallets.py` (then rebuild): it makes the zones, checks their clearance to every rack, wall and box
and the whole tag graph against the pallet places (stops on a problem), and writes the pallets into the world and the tag map
(`pallets:`) with their two leg AprilTags (401...). A robot drives under a pallet from any side (0.74 m free between the
legs, its safety corridor is 0.615 m), lifts it 35 mm off the floor (`jack/cmd` 0.06), carries it and lowers it; the pallet
is held by friction only. The fleet manager's pallet registry tracks them (top-level README, section 6.4).

## Topics and frames (per robot, e.g. agv3)
| | |
|---|---|
| drive | `/agv3/cmd_vel` (from the safety stop) ← `/agv3/cmd_vel_nav` (from the navigator) |
| sensors | `/agv3/scan`, `/agv3/odom`, `/agv3/camera/image_raw` (+`camera_info`), `/agv3/camera_down/image_raw` (+`camera_info`), `/agv3/joint_states` |
| jack | `/agv3/jack/cmd` (std_msgs/Float64, lift height 0 .. 0.06 m); height = `lift_joint` in `/agv3/joint_states` |
| navigation | goal `/agv3/agv/goal_node` (Int32 tag id, −1 cancels), status `/agv3/agv/status`, route `/agv3/agv/route_viz`, obstacle `/agv3/agv/obstacle` |
| model | `/agv3/robot_description` |
| TF | `map → agv3/odom → agv3/base_footprint → agv3/base_link → agv3/camera_*`, `agv3/lidar_1`; tag detections `agv3/det_down_N`, `agv3/det_front_N` |
| shared | `/clock`, `/tf`, `/tf_static`, the tag map (`map → tag_N`, `/agv/graph`) |

## Run
```bash
source ~/ros2_agv/install/setup.bash
ros2 launch agv_fleet fleet.launch.py                       # all 5 robots + navigation + RViz (navigation and RViz start after 40 s)
ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"      # send agv3 to tag 1
ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 303}"    # send agv3 home (its dock tag)
ros2 topic echo /agv3/agv/status
```
Other ways to start:
```bash
ros2 launch agv_fleet fleet.launch.py count:=3 rviz:=false  # only agv1..agv3, without RViz
ros2 launch agv_fleet fleet_sim.launch.py                   # robots only; then:
ros2 launch agv_fleet fleet_nav.launch.py                   # their navigation
ros2 launch agv_fleet agv5.launch.py                        # one robot into an already running world (sim:=false / nav:=false)
```
**RViz goal buttons:** the toolbar has `agv1 goal` ... `agv5 goal` (package `agv_rviz_tools`: RViz's 2D Goal Pose, labelled and
coloured per robot). Pick the button of the robot, click on (or near, < 0.6 m) a tag: that robot drives there.
Gazebo's keyboard Teleop panel drives agv1. Check a robot against Gazebo's ground truth: `python3 src/agv_tag_nav/scripts/drift_check.py 1 301 --ns agv1`.

## Add a robot (e.g. agv6)
1. Add a charging station and its dock tag: `python3 src/agv_tag_nav/scripts/charging_stations.py ... --offsets 2 4 6 -2 <new>` then `add_dock_tags.py` (see their headers), assigning the station to `agv6`.
2. Add `agv6` to `robots:` in `config/fleet.yaml`.
3. `python3 src/agv_fleet/scripts/make_fleet.py` (writes `robots/agv6/`), then `colcon build --symlink-install`.

## Notes
* No traffic management yet: robots only avoid each other through their lidar safety stop (they stop, wait, and continue when the way is clear). Two robots meeting head-on on one lane would wait for each other forever; this is what the fleet manager will solve.
* Speed: up to 0.6 m/s (`v_max` in `nav_params.yaml`), ramps of 0.5 m/s² up / 0.4 m/s² planned braking; the Gazebo drive
  itself limits acceleration (0.8 m/s² up, 1.0 m/s² braking) so speed never jumps. Tags on a straight run are driven over
  without stopping; the robot stops, centres and turns only where the route turns and at the goal.
* Simulation speed (RTX 3060 laptop, 5 robots): about 0.75-0.9 × real time. Gazebo draws every camera image and lidar scan
  inside the simulation loop, so each lidar round (5 Hz) pauses the world for some tens of ms - that is the small remaining
  "stutter". The sensor settings in `config/fleet.yaml` (`cam_hz`, `lidar_hz`, image sizes, `lidar_samples`, `lidar_range`)
  are the knobs.
* The station's front panel carries an AprilTag 36h11 (id 201). It is vertical, and the localiser only accepts tags lying flat on the floor, so it is never mistaken for floor tag 201.
