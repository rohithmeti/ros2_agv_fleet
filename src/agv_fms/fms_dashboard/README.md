# fms_dashboard - web dashboard for the simulated AGV fleet

One Python ROS 2 node with a built-in web server and one HTML page (no npm, no build step).
Started by `ros2 launch fms_bringup fms.launch.py` (argument `dashboard:=false` to leave it out), or alone:
```bash
ros2 run fms_dashboard dashboard --ros-args -p use_sim_time:=true      # then open http://localhost:8080
```

| Panel | Shows / does |
|---|---|
| Header | robots online, tasks, in progress, completed, failed, generator progress |
| System bar | the parts of the system (simulator, navigation, traffic scheduler, fleet adapters, dispatcher, RViz): live state from the ROS graph, ▶ / ■ per part, **Start all** (in order, waiting for each to be ready) / **Stop all**, click a name for its log. Parts started in a terminal show blue and are not started twice |
| Warehouse map | tag graph (lanes in both directions, dock tags yellow), every robot with its number and heading, its planned route (dashed, robot colour) and goal. **Click a tag** to put it into the task form |
| Robots | mode (IDLE, MOVING, WAITING, CHARGING, BLOCKED, OFFLINE), battery, tag -> goal, active task, queue (incl. automatic charging) |
| Tasks | single task: delivery / patrol / go-to / charge, optional robot and priority; **task generator**: N random deliveries / patrols between storage tags, one every S seconds, seeded (same seed = same tasks) |
| Auctions | per task: every robot's bid (start tag, battery now -> after, queue, added cost, predicted finish relative to the best), the winner, no-bid reasons, and after completion the actual vs predicted time and battery |
| Events | auction opened, won by, active, completed (with prediction check), failed |
| Cameras | front or down camera of all five robots (about 4 frames per second) |

## Files
| File | Input -> output |
|---|---|
| `fms_dashboard/server.py` | ROS topics (`/fms/*`, `/agvN/agv/status`, `/agvN/odom`, cameras) -> JSON API and JPEG images over HTTP; HTTP POSTs -> `/fms/submit_task` |
| `static/index.html` | the page: polls `/api/state` 3x per second, draws the map on a canvas at 15 fps, reloads itself when this file changes |

## HTTP API (localhost only by default; parameter `host:=0.0.0.0` opens it to the network, then anyone there can send tasks)
| Request | |
|---|---|
| `GET /api/map` | tag nodes, lanes, dock tags, robot colours |
| `GET /api/state` | robots, the last 60 tasks with bids, events, KPIs |
| `GET /snap/<robot>/<front\|down>` | latest camera image (JPEG); the camera topic is subscribed only while images are requested |
| `GET /stream/<robot>/<front\|down>` | the same as an MJPEG stream, for one viewer (a browser allows only 6 connections per site) |
| `POST /api/task` | `{"type": "delivery", "tags": [128, 57], "wait_s": 3, "robot": "", "priority": false}` (patrol: `"loops"`) |
| `GET /api/system`, `GET /api/system/log?id=nav` | parts with state; the log of a part started from the dashboard (`~/.ros/fms_dashboard/<part>.log`) |
| `POST /api/system/start`, `/api/system/stop` | `{"id": "nav"}` or `{"all": true}`; stop only works for parts the dashboard started; closing the dashboard stops them too |
| `POST /api/generate` | `{"count": 6, "interval_s": 15, "seed": 1, "delivery": true, "patrol": true}`; `POST /api/generate/stop` |

## Notes
* Robot poses on the map: the robot's odometry (20 Hz) corrected with the navigator's map pose (1 Hz), so the dashboard
  does not need to listen to all of `/tf` (cheaper).
* Restarting the dashboard forgets the task history (it only listens; the fleet manager keeps working).
* CPU: each shown camera costs the dashboard some decoding; press **off** in the camera panel when not needed.
