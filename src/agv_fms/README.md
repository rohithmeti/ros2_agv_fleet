# agv_fms - fleet management for the AprilTag AGVs

A small fleet manager made for this AGV fleet: tasks go in, every AGV **bids** for each task with a prediction of
**time and battery**, the best bid wins, the AGV executes it through its own tag navigation, and recharges by itself.
Its planning core is **derived from Open-RMF** (see [`core/NOTICE.md`](core/NOTICE.md)); everything around the core is
written for this application and kept minimal.

```
                    fms_task / fms_status (CLI)
                              |  /fms/submit_task (service)
                              v
                    +--------------------+   /fms/bid_notice      +---------------------------+
                    |  fms_dispatcher    | ---------------------> |  fms_fleet_adapter  agv1  |  (one per AGV,
                    |  auction, one task | <--------------------- |  - robot state (tag, SoC) |   namespace /agvN)
                    |  at a time,        |   /fms/bid_proposal    |  - fms_task TaskPlanner   |
                    |  evaluator picks   | ---------------------> |    (time + battery, auto  |
                    |  the winner        |  /fms/task_assignment  |    charging)              |
                    +--------------------+                        |  - queue + execution      |
                              ^  /fms/task_state, /fms/robot_state +-------------+-------------+
                              +--------------------------------------------------|
                                                     agv/goal_node (tag id) |    ^ agv/status (pose, state)
                                                                            v    |
                                                   agv_tag_nav (navigator, localiser, safety stop) -> Gazebo / robot
                                    fms_battery_sim: odom -> state of charge -> battery_state  (simulation only)
```

## Packages
| Package | Language | What it does |
|---|---|---|
| `core/fms_utils`, `core/fms_traffic`, `core/fms_battery`, `core/fms_task` | C++ | planning core, derived from Open-RMF (navigation graph + route planner, battery models, task planner). See `core/NOTICE.md` |
| `fms_msgs` | msg | `Task`, `BidNotice`, `BidProposal`, `TaskAssignment`, `TaskState`, `RobotState`, `SubmitTask.srv` |
| `fms_common` | C++ lib | tag map (agv_tag_nav YAML) -> **bidirectional** graph (every lane both ways, dock tags = chargers); robot model (speed limits, footprint, battery, power) from parameters |
| `fms_fleet_adapter` | C++ node | per AGV: bids, keeps and executes its task queue (GOTO / WAIT / CHARGE / LIFT / LOWER steps), reports state and prediction accuracy |
| `fms_dispatcher` | C++ node | task intake, auction, evaluator (`quickest_finish`, `least_added_cost`, `least_cost`) |
| `fms_battery_sim` | C++ node | per AGV: simulated battery (drains from odometry with the same power model, charges on the dock tag) |
| `fms_bringup` | launch, config, CLI | `fms.launch.py`, `config/fms.yaml`, `fms_task`, `fms_status` |

## Tasks
| Type | Command | Meaning |
|---|---|---|
| delivery | `fms_task delivery 128 57 --wait 3` | go to tag 128, jack up, wait, go to tag 57, jack down, wait |
| patrol | `fms_task patrol 99 137 --loops 2` | 99 -> 137 -> 99 -> 137 |
| goto | `fms_task goto 57` | drive to tag 57 |
| charge | `fms_task charge --robot agv2` | drive to its charger, charge to `recharge_soc` |
Options: `--robot agvN` (only that robot bids), `--high` (high priority), `--id name`.
Automatic: the planner inserts a **charging stop** whenever a plan would go below `threshold_soc`, and after the last
task the robot **returns to its charger** (interrupted as soon as new work is assigned).

**Jack.** If the fleet has jacks (`jack: true` in `agv_fleet/config/fleet.yaml`, read by the launch file), a delivery
is GOTO pickup, **LIFT**, WAIT, GOTO dropoff, **LOWER**, WAIT. A jack step publishes the height on `/<robot>/jack/cmd`
(`jack_height` 0.06 m, or 0) and is done when `lift_joint` in `/<robot>/joint_states` is within 2 mm of it; if that takes
longer than `jack_timeout` (15 s) the task is `FAILED` and the jack is sent down. `RobotState.mode` shows `LIFTING` /
`LOWERING`. Prediction: `jack_time` (3 s) is added to the wait at each end, so the time and the idle power of the two
jack moves are planned. The jack motor's own energy is not modelled (neither in the prediction nor in
`fms_battery_sim`); `tool_power` is a constant load and stays 0. Nothing is carried yet: there is no rack or tote model.

## How a bid is computed (fleet adapter)
1. Start state = the robot now (nearest tag, heading, battery), or - if it is busy - the predicted end of its current task.
2. The planner (`fms_task::TaskPlanner`) orders the robot's waiting tasks **plus the new one** and predicts each one's
   finish time and battery, inserting charging stops where needed. Travel times come from the route planner on the
   tag graph with the robot's speed/acceleration limits; battery from the motion + ambient power models.
3. Proposal = queue cost without / with the new task, predicted finish time and battery of the new task.
   No proposal (with the reason) if the battery cannot do it even after charging.
The dispatcher waits for all robots (or `bid_window_s`) and takes the best by the configured evaluator.

## Run
```bash
source ~/ros2_agv/install/setup.bash
ros2 launch agv_fleet fleet.launch.py            # simulator + 5 AGVs + navigation + RViz
ros2 launch fms_bringup fms.launch.py            # fleet manager (after the robots are localised, ~60 s)
ros2 run fms_bringup fms_status                  # live table: mode, tag, battery, task, queue
ros2 run fms_bringup fms_task delivery 128 57
```
Settings: `fms_bringup/config/fms.yaml` (robot model, battery, thresholds, evaluator, start battery per robot).

## Verified (2026-11-11, simulation, 5 AGVs)
* Auction: all 5 adapters bid within the window; the nearest free robot wins (`quickest_finish`).
* Battery: agv3 started at 27 %; its bids include a charge first (finish ~250 s later), so it never won; the others did.
* Execution: delivery, patrol, automatic return-to-charger and charging to 100 % all completed.
* Prediction accuracy (time in simulated seconds, from assignment to completion):

| Task | Robot | Actual | Predicted | Battery actual / predicted |
|---|---|---|---|---|
| patrol 99<->137 x2 | agv1 | 103.0 s | 63.7 s | 90.5 % / 93.7 % |
| delivery 128->57 | agv4 | 129.7 s | 87.2 s | 88.0 % / 91.4 % |
| delivery 1->165 | agv2 | 141.8 s | 98.0 s | 86.8 % / 90.3 % |

  The planner is ~1.5x optimistic: it assumes smooth motion, while the AGV stops, creeps and centres on the tag at every
  turn. Calibrating the time model to the AGV's stop-and-turn behaviour is the next step.

## Roadmap
1. ~~Fleet adapter bidding (location + battery)~~ - done
2. ~~Task allocation and dispatch, CLI~~ - done
3. Calibrate the time model to the real AGV motion (stop-and-centre at turns)
4. **Traffic deconfliction** on the bidirectional graph (two robots must never use one lane in opposite directions)
5. ~~Jack: lift at pickup, lower at dropoff~~ - done; next: a load to carry (rack / tote), jack energy
