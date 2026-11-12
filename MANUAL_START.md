# Manual start - every part by hand, one terminal each

This starts the whole system from scratch, in order: **simulator -> navigation -> fleet manager -> tasks**. Every part
prints what it is doing, so if something goes wrong you see at once which part it is.
(The same thing with buttons: [DASHBOARD.md](DASHBOARD.md). Install and build first: [README.md](README.md#2-install-and-build).)

In **every** new terminal first:
```bash
source ~/ros2_agv/install/setup.bash
```

| Step | Terminal | Part | Command |
|---|---|---|---|
| 1 | T1 | simulator: warehouse, 5 AGVs, 6 pallets | `ros2 launch agv_fleet fleet_sim.launch.py` |
| 2 | T2 | navigation of all AGVs | `ros2 launch agv_fleet fleet_nav.launch.py` |
| 3 | T3 | traffic scheduler | `ros2 launch fms_bringup traffic.launch.py` |
| 4 | T4 | pallet registry | `ros2 launch fms_bringup pallets.launch.py` |
| 5 | T5 | fleet adapters (one per AGV) | `ros2 launch fms_bringup fleet_adapters.launch.py` |
| 6 | T6 | task dispatcher | `ros2 launch fms_bringup dispatcher.launch.py` |
| 7 | T7 | tasks | `ros2 run fms_bringup fms_task ...` / `fms_task_generator ...` |
| - | T8 | (optional) live status | `ros2 run fms_bringup fms_status` |
| - | T9 | (optional) RViz | `ros2 launch agv_fleet rviz.launch.py view:=showcase` |

```
 T1 Gazebo ──scan, odom, cameras──► T2 navigation (per AGV: tag detector -> localiser -> navigator -> safety stop) ──► cmd_vel
                                        ▲ route of granted tags          │ status (state, route, pose)
                                        │                                ▼
 T3 traffic scheduler ◄─reserve path── T5 fleet adapters (bid, queue, drive, jack) ──jack events──► T4 pallet registry
                       ──grants──►          ▲ auctions, assignments          │ bids                      │ pallet moves
                                            │                                ▼                           ▼
                                        T6 dispatcher ◄────────────────── tasks ◄──── T7 fms_task / generator / dashboard
```

---

## 1. Simulator (T1)
```bash
ros2 launch agv_fleet fleet_sim.launch.py
```
Gazebo opens the warehouse with **agv1..agv5** on their dock tags 301-305 in front of their charging stations, and
**11 pallets**: pallet_1..pallet_5 on tags 271, 272, 273, 274, 276 (top row, 2 m or more apart) and pallet_6..pallet_11 on the
marked places of the exit corner (tags 7, 509, 510, 511, 512, 513). The drop places are 3 x 2 grids in the warehouse's
yellow-black taped areas: drop_west 531-538, drop_east 541-547 (free), drop_centre 518, 1, 519, 522-524. The first start
takes 1-2 minutes.
**Check:** `ros2 topic hz /agv1/scan` shows about 5 Hz.

## 2. Navigation (T2)
```bash
ros2 launch agv_fleet fleet_nav.launch.py
```
Starts the tag map and, for every AGV, its tag detector, localiser, navigator and safety stop.
**Check:** five lines `localised from tag 30N (down): robot at (14.00, ...)`.
Test one robot without the fleet manager: `ros2 topic pub --once /agv3/agv/goal_node std_msgs/msg/Int32 "{data: 1}"`.

## 3. Traffic scheduler (T3)
```bash
ros2 launch fms_bringup traffic.launch.py
```
Every AGV reserves its path here; the scheduler grants each one only the tags it may drive now, so two AGVs never use the
same lane or tag at the same time (one waits, `WAIT_TRAFFIC`, until the other has passed).
**Check:** `traffic manager ready`; later one `reservation` line per robot and `granted (tags): ...` on every change.

## 4. Pallet registry (T4)
```bash
ros2 launch fms_bringup pallets.launch.py
```
Knows where every pallet is, checks each pick-up against the pallet's AprilTags and logs every move.
**Check:** `start ... 11 pallets: pallet_1@271, pallet_2@272, ...`. The log file: `~/.ros/fms_pallet_log.csv`.

## 5. Fleet adapters (T5)
```bash
ros2 launch fms_bringup fleet_adapters.launch.py
```
One adapter per AGV (+ its simulated battery): it bids for tasks, keeps the robot's queue and drives it tag by tag.
**Check:** per robot `agvN: 316 tags, 956 lanes (both directions), charger tag 30N, ... jack`.

## 6. Dispatcher (T6)
```bash
ros2 launch fms_bringup dispatcher.launch.py
```
**Check:** `dispatcher ready: evaluator quickest_finish`. For every task it prints the auction: every robot's bid and the winner.

## 7. Tasks (T7)
Pallet pick and place (the main use):
```bash
ros2 run fms_bringup fms_task pallet pallet_1            # pallet_1 to its default drop place (tag 531)
ros2 run fms_bringup fms_task pallet pallet_6 507        # pallet_6 to tag 507 (the free place of the north block)
ros2 run fms_bringup fms_task_generator --pallets default   # every pallet to its default drop place, one every 20 s
ros2 run fms_bringup fms_task_generator --pallets home      # ... and all back home
```
Other tasks:
```bash
ros2 run fms_bringup fms_task delivery 128 57 --wait 3   # drive to 128, jack up, drive to 57, jack down
ros2 run fms_bringup fms_task patrol 99 137 --loops 2
ros2 run fms_bringup fms_task goto 57 --robot agv3
ros2 run fms_bringup fms_task charge --robot agv2
ros2 run fms_bringup fms_task_generator --count 10 --interval 20 --kinds delivery,patrol --seed 1
```
Watch: `ros2 run fms_bringup fms_status` (robots: mode, tag, battery, jack, task, queue; pallets: where, home, default
drop, leg tags, last seen).

---

## Short form (two terminals)
```bash
ros2 launch agv_fleet fleet.launch.py          # T1 + T2 + RViz
ros2 launch fms_bringup fms.launch.py          # T3 + T4 + T5 + T6 + the dashboard (after the robots are localised)
```

## Stop
`Ctrl+C` in every terminal, the last one first. After a crash: `~/ros2_agv/src/agv_tag_nav/scripts/stop_all.sh`.

## When something does not work
| Symptom | Look at |
|---|---|
| no robot in Gazebo / no `/agv1/scan` | T1; leftovers of an earlier run: `stop_all.sh`, then start again |
| `not localised yet` | T2: the robot must stand on a tag |
| robot does not move | T2 `ros2 topic echo /agv1/agv/status`: `BLOCKED` = something in front of the lidar |
| robot stands in `WAIT_TRAFFIC` | T3: it waits for its next tags; another robot holds them |
| task stays `BIDDING` / `FAILED: no feasible bid` | T5 adapters running? battery? |
| `fms_task pallet` rejected | the reason is printed (pallet carried, target tag taken, ...); T4 shows the pallets |
| a part died (`process has died`) | its terminal shows the error; after changing `fms_msgs`, rebuild everything that uses it: `colcon build --symlink-install --packages-above fms_msgs` |
| simulation jerky | performance power profile (`system76-power profile performance`), discrete GPU |
