# Dashboard - start and run everything from the browser

The dashboard is one ROS 2 node with a small web server (`fms_dashboard`). It can **start every part of the system**
itself, shows the fleet live and sends tasks - including pallet pick and place. Nothing to install besides the workspace.

## 1. Start it
```bash
source ~/ros2_agv/install/setup.bash
ros2 launch fms_bringup dashboard.launch.py
```
Open **http://localhost:8080** in a browser (Chrome, Firefox, Brave ...). It is only reachable from this computer.

## 2. Start the system: the System bar (top)
Press **Start all**. The dashboard starts the parts in order and waits for each one to be ready:

```
Simulator  ->  (waits for /clock)  ->  Navigation  ->  (waits until all AGVs are localised)
           ->  Traffic scheduler  ->  Pallet registry  ->  Fleet adapters  ->  Task dispatcher
```
This takes about 2 minutes. Each part has a light:

| Light | Meaning |
|---|---|
| green | running, started by the dashboard |
| blue | running, started somewhere else (e.g. in a terminal - see [MANUAL_START.md](MANUAL_START.md)) |
| grey | stopped |
| red | crashed - click its name to see its log |

* **▶ / ■** start or stop one part. **Click a part's name** to see its log (last 60 lines, live).
* **RViz** has its own ▶ (showcase view: lidar, TF frames, every robot's camera).
* **Stop all** stops everything the dashboard started. Closing the dashboard does the same.
* Parts already running (blue) are never started twice, so terminals and dashboard can be mixed.

## 3. The screen
| Panel | What it shows / does |
|---|---|
| Header | KPIs: AGVs online, Orders, In progress, Completed, Failed, **Pallets in storage** (e.g. 11/11) |
| System bar | every part with its light, ▶ / ■, Start all / Stop all (section 2) |
| Floor plan | the tag graph (dots = tags, lines = lanes), the storage areas (**Storage W / C / E**, **Staging N**, **Inbound dock**), the charging docks, every AGV with its number, its planned route (in the AGV's colour) and the **pallets** (a carried one rides on its AGV). Click a tag to use it as a station in a form |
| AGV fleet | per AGV: **State** (IDLE, MOVING, WAIT_TRAFFIC, LIFTING, WAITING, LOWERING, CHARGING, BLOCKED), Battery, Node → target, **Load** (empty / the pallet it carries), Order, Order queue |
| Transport orders | three tabs: **New order**, **Pallet moves** (section 4), **Order generator** (section 5) |
| Order assignment | every order: each AGV's bid (from tag, battery now → after, queue, added cost, predicted finish), the **winner**, and when done: actual vs predicted time and battery |
| Event log | auctions, winners, order progress, pallet picks and drops, system starts and stops |
| AGV cameras | front or down camera of all five AGVs (**off** by default - each costs CPU) |

## 4. Pallet pick and place (Transport orders -> Pallet moves)
| Column | |
|---|---|
| Load unit | pallet_1 .. pallet_11 |
| Location | `tag 271`, or `on agv3` while carried, plus the move order on its way |
| Origin | where it stands when the simulation starts (its home) |
| Destination | target tag - starts as its **default storage place** (`agv_fleet/config/pallets.yaml`). Type a tag, or click in the field and then click a tag on the floor plan |
| Move | sends this one move |
| ID tags | its two AprilTag ids on the legs - its identity |
| Last seen | the AGV whose front camera last saw one of its ID tags, and where |

* **Put away all** sends every pallet that has a destination, one order every N seconds ("release one order every ... s").
* **Return all to origin** moves every pallet back to its home tag.
* A move is checked before it is sent: the pallet must be standing (not carried, no move on its way) and the target tag
  must be free (no pallet, no other move going there). Otherwise the reason is shown under the buttons.

Default places (change them in `src/agv_fleet/config/pallets.yaml`, or just type other tags in the page). The places are
marked on the floor (a square of yellow-black tape per place; the drop zones are the warehouse's own taped areas; zones in
`src/agv_fleet/config/pallet_zones.yaml`):

| Pallet | Home tag | Default drop |
|---|---|---|
| pallet_1 .. pallet_5 | 271, 272, 273, 274, 276 (top row) | 531, 532, 533, 536, 537 (drop_west) |
| pallet_6 | 7 (exit corner) | 518 (drop_centre) |
| pallet_7 .. pallet_11 | 509, 510, 511, 512, 513 (exit corner) | 1, 519, 522, 523, 524 (drop_centre) |

Free places for other moves: drop_east 541, 542, 209, 545, 546, 547 (and 538 in drop_west).

Every pick-up and drop is written to `~/.ros/fms_pallet_log.csv` (time, event, pallet, tag, robot, task, detail) and shown
under Event log.

## 5. Other orders
* **New order:** **Transport (pick → drop)** (source + destination station, dwell time: jack up at the source, down at
  the destination), **Loop** (two stations, back and forth), **Move to station**, **Send to charger**; optionally one AGV
  and high priority, then **Create order**. Click tags on the floor plan to fill the station fields.
* **Order generator:** N random transports / loops between storage tags, one every S seconds; the same random seed gives
  the same orders (repeatable experiments).

## 6. If it does not work
| Problem | What to do |
|---|---|
| page does not open | is `dashboard.launch.py` running? Look at its terminal; port 8080 must be free (`dashboard.launch.py port:=8081`) |
| Start all stays on "Starting..." | click the part's name to see its log; the simulator's first start takes 1-2 minutes |
| a light turns red | click it: the log shows why. After changing `fms_msgs`: `colcon build --symlink-install --packages-above fms_msgs` |
| orders stay "BIDDING" | the dispatcher or the fleet adapters are not running (System bar) |
| robots never move | Navigation must show `5/5 navigators`; the AGVs must be localised (their tags show under Node → target in the AGV fleet table) |
| a pallet move is rejected | the reason is shown: pallet carried, a move on its way, or the target tag is taken |
| page slow / laptop hot | switch the cameras off; use the performance power profile |
| something keeps running after closing | `~/ros2_agv/src/agv_tag_nav/scripts/stop_all.sh` |

## 7. For developers
* Code: `src/agv_fms/fms_dashboard/` - `fms_dashboard/server.py` (ROS node + HTTP), `static/index.html` (the page; it
  reloads itself when the file changes).
* Logs of parts started from the dashboard: `~/.ros/fms_dashboard/<part>.log`.
* HTTP API (localhost only): `GET /api/state`, `/api/map`, `/api/system`, `/api/system/log?id=<part>`, `/snap/<robot>/<front|down>`;
  `POST /api/task`, `/api/generate`, `/api/pallet/move`, `/api/pallet/all`, `/api/system/start`, `/api/system/stop`
  (details at the top of `server.py`).
