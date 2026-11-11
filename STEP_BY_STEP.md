# Step by step - one part per terminal

For a demo or for debugging, start each part of the system in **its own terminal**, in this order. Every terminal prints
what its part is doing, so when something crashes or goes wrong you see at once which part it is.
In **every** terminal first:
```bash
source ~/ros2_agv/install/setup.bash
```
(A terminal with tabs or splits - Terminator, tmux, VS Code - makes this comfortable.)

| Terminal | Part | Command |
|---|---|---|
| T1 | simulator: warehouse + 5 AGVs | `ros2 launch agv_fleet fleet_sim.launch.py` |
| T2 | navigation of all AGVs | `ros2 launch agv_fleet fleet_nav.launch.py` |
| T3 | traffic scheduler | `ros2 launch fms_bringup traffic.launch.py` *(being connected to the adapters, see below)* |
| T4 | fleet adapters of all AGVs | `ros2 launch fms_bringup fleet_adapters.launch.py` |
| T5 | task dispatcher (auctions) | `ros2 launch fms_bringup dispatcher.launch.py` |
| T6 | task generator | `ros2 run fms_bringup fms_task_generator --count 10 --interval 20` |
| optional | RViz | `ros2 launch agv_fleet rviz.launch.py` (`view:=showcase`: lidar, TF, cameras) |
| optional | web dashboard | `ros2 launch fms_bringup dashboard.launch.py` -> http://localhost:8080 |
| optional | single tasks / live table | `ros2 run fms_bringup fms_task delivery 128 57` · `ros2 run fms_bringup fms_status` |

## The flow
```
 T1  Gazebo: world + agv1..agv5          publishes /agvN/scan, /agvN/odom, /agvN/camera*/image_raw    <- /agvN/cmd_vel
       │                                                                                                   ▲
 T2  navigation, per AGV:  tag_detector -> tag_localizer -> tag_navigator -> safety_stop -------------------┘
       (+ the shared tag map: map -> tag_N)        ▲ /agvN/agv/goal_node (tag)      │ /agvN/agv/status (state, route, pose)
                                                   │                                ▼
 T4  fleet adapter, per AGV (+ simulated battery): bids, keeps its queue, drives its AGV tag by tag
                                                   ▲ /fms/bid_notice, /fms/task_assignment   │ /fms/bid_proposal, /fms/robot_state
                                                   │                                          ▼
 T5  dispatcher: one auction per task, best bid wins                    ◄── /fms/submit_task ◄── T6 task generator
 T3  traffic scheduler: grants each AGV the lanes/tags it may drive next   (next step)
```
Each layer only needs the layers above it in this list: the AGVs drive without the fleet manager (RViz buttons or
`ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"`), and the fleet manager parts can be stopped
and started again while the AGVs keep running.

## The automatic way: the dashboard starts everything
```bash
ros2 launch fms_bringup dashboard.launch.py           # open http://localhost:8080
```
The **System** bar at the top lists the same parts. **Start all** starts them in order (simulator -> waits for `/clock`
-> navigation -> waits until all AGVs are localised -> traffic scheduler, fleet adapters, dispatcher); each part also has
its own ▶ / ■ buttons, and clicking its name shows its log. The light shows its state: green = started by the dashboard,
blue = running but started elsewhere (e.g. in a terminal), grey = stopped, red = crashed. Both ways can be mixed: parts
started in terminals are recognised and not started twice. Logs of dashboard-started parts: `~/.ros/fms_dashboard/<part>.log`.

---

## T1 - simulator
```bash
ros2 launch agv_fleet fleet_sim.launch.py            # count:=3 for only agv1..agv3
```
Gazebo opens; the five AGVs stand on their dock tags 301-305 in front of their charging stations (first start 1-2 min).
**Check:** `ros2 topic hz /agv1/scan` (about 5 Hz).

## T2 - navigation of all AGVs
```bash
ros2 launch agv_fleet fleet_nav.launch.py
```
Starts the shared tag map and, for every AGV, its detector, localiser, navigator and safety stop. Output lines start with
the robot, e.g. `[agv3.tag_localizer]`.
**Check:** five lines `localised from tag 30N (down): robot at (14.00, ...)`.
(Debugging one robot: `ros2 launch agv_fleet tag_map.launch.py` once, then `ros2 launch agv_fleet robot.launch.py robot:=agv3 sim:=false`.)

## T3 - traffic scheduler
```bash
ros2 launch fms_bringup traffic.launch.py
```
Hosts the core's blockade moderator: every AGV reserves its path (the tags it will drive over), the scheduler grants each
one the part of its path it may drive now, so that two AGVs never use the same lane or tag at the same time. It prints each
reservation and every change of the granted ranges. **Status:** the scheduler runs; the fleet adapters are being connected
to it - until then the AGVs avoid each other only with their lidar safety stop.

## T4 - fleet adapters
```bash
ros2 launch fms_bringup fleet_adapters.launch.py     # robots:=agv1,agv3 for only some; battery_sim:=false without batteries
```
**Check:** per robot `agvN: 297 tags, 926 lanes (both directions), charger tag 30N, battery 0.50 Ah @ 24 V`.
Then, for every auction, each adapter prints its bid: `bid task_2: from tag 303, battery 100% -> 91%, queue 0, cost ...`.

## T5 - task dispatcher
```bash
ros2 launch fms_bringup dispatcher.launch.py
```
**Check:** `dispatcher ready: evaluator quickest_finish, bid window 2.0 s`. For every task it prints the auction table
(every robot's bid) and the winner.

## T6 - task generator
```bash
ros2 run fms_bringup fms_task_generator --count 10 --interval 20                         # deliveries
ros2 run fms_bringup fms_task_generator --count 6 --interval 15 --kinds delivery,patrol --seed 3
```
Prints each task it sends and what happens to it (`auction won by agv3`, `active`, `completed: took 140 s (predicted
95 s)`), and at the end a summary. Same `--seed` = same tasks.

---

## When something does not work
| Symptom | Look at |
|---|---|
| no robot in Gazebo / no `/agv1/scan` | T1; leftovers from an earlier run: `src/agv_tag_nav/scripts/stop_all.sh`, then start again |
| `not localised yet` | T2: the robot must stand on a tag; `ros2 topic hz /agv1/camera_down/image_raw` |
| robot does not move to a goal | T2 `ros2 topic echo /agv1/agv/status`: `BLOCKED` = the lidar sees something ahead |
| task stays `BIDDING`, or `FAILED: no feasible bid` | T4: adapters running? battery? `ros2 topic echo /fms/robot_state` |
| task won but the robot stays idle | T4 lines of that robot (GOTO step), then T2 for its navigator |

Stop: `Ctrl+C` in every terminal (reverse order is cleanest). After a crash: `src/agv_tag_nav/scripts/stop_all.sh`.
