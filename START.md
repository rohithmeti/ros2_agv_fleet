# START - how to launch everything

Two ways to run the fleet: **(A) from the web dashboard** (one command, then buttons) or **(B) with launch files**, one
part per terminal (best for demos and debugging). Both start the same parts and can be mixed.
Details of every part: [STEP_BY_STEP.md](STEP_BY_STEP.md) · everything else: [README.md](README.md).

## 0. Once: install and build
```bash
sudo apt install -y git python3-colcon-common-extensions ros-humble-ros-gz ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-rviz2 ros-humble-tf2-ros-py \
  python3-opencv python3-numpy python3-scipy python3-yaml \
  libeigen3-dev libccd-dev nlohmann-json3-dev libyaml-cpp-dev
git clone https://github.com/rohithmeti/ros2_agv_fleet.git ~/ros2_agv
cd ~/ros2_agv && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```
In **every** new terminal: `source ~/ros2_agv/install/setup.bash`

---

## A. Dashboard way (simplest)
```bash
ros2 launch fms_bringup dashboard.launch.py          # then open http://localhost:8080
```
1. **System** bar (top): **Start all** - starts in order: simulator -> navigation -> traffic scheduler -> fleet adapters
   -> dispatcher (about 2 minutes; every part turns green). ▶ / ■ start or stop one part, click a name to see its log.
   **RViz** has its own ▶ (showcase view: lidar, TF, cameras).
2. **Tasks** panel: Delivery / Patrol / Go to / Charge - click the tags on the map (or type them), **Submit task**.
   **Task generator** tab: N random tasks, one every S seconds.
3. Watch the **Auctions** (every robot's bid, the winner), the **Robots** table (mode, battery, task, queue) and the map.
4. **Stop all** when done (closing the dashboard also stops what it started).

## B. Launch-file way (one part per terminal)
| Terminal | Part | Command |
|---|---|---|
| T1 | simulator: warehouse, 5 AGVs, pallets | `ros2 launch agv_fleet fleet_sim.launch.py` |
| T2 | navigation of all AGVs | `ros2 launch agv_fleet fleet_nav.launch.py` |
| T3 | traffic scheduler | `ros2 launch fms_bringup traffic.launch.py` |
| T4 | fleet adapters (+ batteries) | `ros2 launch fms_bringup fleet_adapters.launch.py` |
| T5 | task dispatcher | `ros2 launch fms_bringup dispatcher.launch.py` |
| T6 | task generator | `ros2 run fms_bringup fms_task_generator --count 10 --interval 20` |
| optional | RViz | `ros2 launch agv_fleet rviz.launch.py` (`view:=showcase`) |
| optional | dashboard | `ros2 launch fms_bringup dashboard.launch.py` |
Start T2 when Gazebo shows the robots; T3-T5 when T2 printed five `localised from tag 30N`.

Short form, two terminals:
```bash
ros2 launch agv_fleet fleet.launch.py                # T1 + T2 + RViz
ros2 launch fms_bringup fms.launch.py                # T3 + T4 + T5 + dashboard
```

## Give tasks (any terminal)
```bash
ros2 run fms_bringup fms_task delivery 128 57 --wait 3     # pick up at tag 128, drop at tag 57 (jack lifts / lowers)
ros2 run fms_bringup fms_task delivery 119 121             # move pallet_1 (stands on tag 119) to tag 121
ros2 run fms_bringup fms_task patrol 99 137 --loops 2
ros2 run fms_bringup fms_task goto 57 --robot agv3
ros2 run fms_bringup fms_task charge --robot agv2
ros2 run fms_bringup fms_status                            # live table: mode, tag, battery, task, queue
```
Pallets stand on tags **119**, **125** and **15**. Without the fleet manager, one robot directly:
RViz button **agvN goal**, or `ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"`;
jack by hand: `ros2 topic pub --once /agv3/jack/cmd std_msgs/msg/Float64 "{data: 0.06}"` (0.0 = down).

## One AGV only (no fleet)
```bash
ros2 launch agv_tag_nav agv01_navigation.launch.py   # one AGV in the warehouse, starts on tag 1; RViz 2D Goal Pose on a tag
```

## Stop
`Ctrl+C` in every terminal (or **Stop all** in the dashboard). Leftovers after a crash:
`~/ros2_agv/src/agv_tag_nav/scripts/stop_all.sh`

## If the simulation looks jerky
Gazebo draws every camera and lidar inside the simulation loop. Laptop: use the performance power profile
(`system76-power profile performance`, or your system's equivalent) and the discrete GPU; switch the dashboard cameras off.
