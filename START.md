# START - command cheat-sheet (details: [README.md](README.md))

Every new terminal: `source ~/ros2_agv/install/setup.bash`. First time: install and build, README section 2.

## Fleet (5 AGVs) and fleet manager
| What | Command |
|---|---|
| warehouse + 5 AGVs + navigation + RViz | `ros2 launch agv_fleet fleet.launch.py` |
| fleet manager (after the robots are localised) | `ros2 launch fms_bringup fms.launch.py` |
| live robot / task table | `ros2 run fms_bringup fms_status` |
| delivery / patrol / go-to / charge | `ros2 run fms_bringup fms_task delivery 128 57` · `patrol 99 137 --loops 2` · `goto 57` · `charge --robot agv2` |
| task options | `--robot agvN` (only that robot), `--high` (priority), `--wait S` (delivery wait), `--id NAME` |
| one robot directly | RViz button **agvN goal**, or `ros2 topic pub --once /agvN/agv/goal_node std_msgs/msg/Int32 "{data: TAG}"` |
| robot status | `ros2 topic echo /agvN/agv/status` |
| check a robot against ground truth | `python3 src/agv_tag_nav/scripts/drift_check.py 1 301 --ns agv1` |
| fleet manager settings | `src/agv_fms/fms_bringup/config/fms.yaml` |
| fleet settings (robots, sensors) | `src/agv_fleet/config/fleet.yaml`, then `python3 src/agv_fleet/scripts/make_fleet.py` + rebuild |
| stop everything | `src/agv_tag_nav/scripts/stop_all.sh` |

## One AGV (Version 2, warehouse, starts on tag 1)
| What | Command |
|---|---|
| sim + navigation + RViz | `ros2 launch agv_tag_nav agv01_navigation.launch.py` (`rviz:=false`, `layout:=grid`, `x:= y:= yaw:=`) |
| goal | RViz **2D Goal Pose** on a tag, or `ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 253}"` (`-1` cancels) |
| drive by hand | Gazebo Teleop panel: tick the keyboard box, click the 3D view, use the keys |
| map a world with SLAM | `ros2 launch agv_tag_nav agv01_mapping.launch.py`, then `src/agv_tag_nav/scripts/save_map.sh <name>` |
| make a tag grid | `python3 src/agv_tag_nav/scripts/make_tag_ortho.py --map <map.yaml> --world-in <world.sdf> --name <name>` |

## Version 1 (old: 10 x 10 m room, 20 tags) - see old_agv/README.md
```bash
ros2 launch agv_v1_description sim_ign.launch.py            # terminal 1
ros2 launch agv_tag_nav agv_tag_nav.launch.py               # terminal 2
ign service -s /world/indoor_world/set_pose --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean --timeout 2000 \
  --req 'name: "my_robot2" position {x: -0.22 y: -0.8 z: 0.05} orientation {w: 1.0}'      # put the robot on tag 8 once
ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 14}"
```

New files and C++ changes need `colcon build --symlink-install`; edits to existing Python / launch / YAML files do not.
