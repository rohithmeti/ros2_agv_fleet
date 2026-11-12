"""agv_fms dashboard: one ROS 2 node + a small web server (no build step, no npm).

Open http://localhost:8080 in a browser.
  GET  /                      the page (static/index.html)
  GET  /api/map               tag graph: nodes, lanes, dock tags, robot colours
  GET  /api/state             robots (pose, mode, battery, task, queue, route), tasks with their bids, events, KPIs
  GET  /snap/<robot>/<cam>    latest camera image as JPEG (cam = front | down); the camera topic is only subscribed while watched
  GET  /stream/<robot>/<cam>  the same as an MJPEG stream (for a single viewer, e.g. VLC)
  POST /api/task              {type, tags, loops, wait_s, robot, priority} -> /fms/submit_task
  POST /api/generate          {count, interval_s, seed, delivery, patrol} -> random tasks, one every interval_s
  POST /api/generate/stop
  POST /api/pallet/move       {"pallet": "pallet_3", "to_tag": 205} (-1 = its default drop) -> /fms/move_pallet
  POST /api/pallet/all        {"to": "default" | "home", "interval_s": 20, "targets": {"pallet_1": 192, ...}}
  GET  /api/system            the parts of the system: managed by this dashboard or started elsewhere, live status, log tail
  POST /api/system/start      {"id": "nav"} or {"all": true} (in order, each only if it is not already running)
  POST /api/system/stop       {"id": "nav"} or {"all": true} (only parts this dashboard started)
In : /fms/robot_state, /fms/bid_notice, /fms/bid_proposal, /fms/task_assignment, /fms/task_state, /agvN/agv/status,
     /agvN/odom (smooth robot poses: odometry corrected by the navigator's map pose, 1 Hz - cheaper than all of /tf),
     /agvN/camera*/image_raw (only while a camera is shown)
"""
import json
import math
import os
import random
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from nav_msgs.msg import Odometry

from fms_msgs.msg import BidNotice, BidProposal, PalletStates, RobotState, Task, TaskAssignment, TaskState
from fms_msgs.srv import MovePallet, SubmitTask

TYPES = {Task.DELIVERY: 'delivery', Task.PATROL: 'patrol', Task.CHARGE: 'charge', Task.GOTO: 'goto'}
TYPE_IDS = {v: k for k, v in TYPES.items()}
STATUS = ['QUEUED', 'BIDDING', 'ASSIGNED', 'ACTIVE', 'COMPLETED', 'FAILED', 'CANCELLED']
CAMS = {'front': 'camera/image_raw', 'down': 'camera_down/image_raw'}
# the parts of the system, in start order (the same launch files as the one-terminal-per-part way, MANUAL_START.md)
PARTS = [
    ('sim', 'Simulator: warehouse + AGVs', ['ros2', 'launch', 'agv_fleet', 'fleet_sim.launch.py']),
    ('nav', 'Navigation (all AGVs)', ['ros2', 'launch', 'agv_fleet', 'fleet_nav.launch.py']),
    ('traffic', 'Traffic scheduler', ['ros2', 'launch', 'fms_bringup', 'traffic.launch.py']),
    ('adapters', 'Fleet adapters (all AGVs)', ['ros2', 'launch', 'fms_bringup', 'fleet_adapters.launch.py']),
    ('dispatcher', 'Task dispatcher', ['ros2', 'launch', 'fms_bringup', 'dispatcher.launch.py']),
    ('pallets', 'Pallet registry', ['ros2', 'launch', 'fms_bringup', 'pallets.launch.py']),
    ('rviz', 'RViz (showcase view)', ['ros2', 'launch', 'agv_fleet', 'rviz.launch.py', 'view:=showcase']),
]
LOG_DIR = os.path.expanduser('~/.ros/fms_dashboard')


def stamp_s(t):
    return t.sec + t.nanosec * 1e-9


class Dashboard(Node):
    def __init__(self):
        super().__init__('fms_dashboard')
        self.port = self.declare_parameter('port', 8080).value
        self.host = self.declare_parameter('host', '127.0.0.1').value   # 0.0.0.0 to open it to the network (anyone there can send tasks)
        fleet_dir = get_package_share_directory('agv_fleet')
        fleet = yaml.safe_load(open(os.path.join(fleet_dir, 'config', 'fleet.yaml')))
        self.robots = list(fleet['robots'])
        tag_map = yaml.safe_load(open(os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])))
        self.colours = {}
        for r in self.robots:
            try:
                self.colours[r] = yaml.safe_load(open(os.path.join(fleet_dir, 'robots', r, 'robot.yaml'))).get('colour', 'grey')
            except OSError:
                self.colours[r] = 'grey'
        nodes = {int(k): (float(v['x']), float(v['y'])) for k, v in tag_map['nodes'].items()}
        docks = tag_map.get('docks', {})
        self.service_tags = set(int(i) for i in docks.get('added_ids', []))       # dock + spine tags: not for random tasks
        # pallet zones (marked places), for the map
        zones, self.zone_of = {}, {}
        for zn, z in (tag_map.get('zones') or {}).items():
            zones[zn] = {'cells': [[int(c), *nodes[int(c)]] for c in z['cells'] if int(c) in nodes], 'square': float(z['square'])}
            if z.get('border_rect'):                     # taped area of the warehouse floor around the zone
                zones[zn]['border_rect'] = [float(v) for v in z['border_rect']]
            self.zone_of.update({int(c): zn for c in z['cells']})
        self.map = {'nodes': {str(k): v for k, v in nodes.items()},
                    'edges': [[int(e['from']), int(e['to'])] for e in tag_map['edges']],
                    'docks': {r: int(d['tag']) for r, d in docks.get('robots', {}).items()},
                    'zones': zones,
                    'robots': self.robots, 'colours': self.colours}
        self.nodes = nodes

        self.lock = threading.Lock()
        self.robot_state = {}          # name -> dict
        self.nav = {}                  # name -> navigator status (route, next)
        self.tasks = {}                # id -> task record
        self.order = []                # task ids, oldest first
        self.events = []               # (wall time, text)
        self.gen = None                # running generator thread state
        self.page_version = 0.0        # the page reloads itself when index.html changes (set in main)

        rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(RobotState, '/fms/robot_state', self.on_robot_state, 10)
        self.create_subscription(BidNotice, '/fms/bid_notice', self.on_notice, rel)
        self.create_subscription(BidProposal, '/fms/bid_proposal', self.on_bid, rel)
        self.create_subscription(TaskAssignment, '/fms/task_assignment', self.on_assignment, rel)
        self.create_subscription(TaskState, '/fms/task_state', self.on_task_state, rel)
        for r in self.robots:
            self.create_subscription(String, f'/{r}/agv/status', lambda m, r=r: self.on_nav(r, m), 10)
        self.submit = self.create_client(SubmitTask, '/fms/submit_task')
        self.move = self.create_client(MovePallet, '/fms/move_pallet')
        self.pallets = []              # from the pallet registry
        self.create_subscription(PalletStates, '/fms/pallets', self.on_pallets,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/fms/pallet_events', self.on_pallet_event, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        self.odom = {}                 # name -> (x, y, yaw) in its odom frame, latest
        self.offset = {}               # name -> (dx, dy, dyaw): map pose = offset applied to the odom pose
        for r in self.robots:
            self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.on_odom(r, m), qos_profile_sensor_data)

        self.procs = {}                # part id -> Popen started by this dashboard
        self.stopped_at = {}           # part id -> when this dashboard stopped it
        self.starting = False
        os.makedirs(LOG_DIR, exist_ok=True)
        self.cams = {}                 # (robot, cam) -> {'sub', 'jpeg', 'stamp', 'last_use', 'frame'}
        self.cam_lock = threading.Lock()
        self.create_timer(1.0, self.drop_idle_cameras)

    # ------------------------------------------------------------------ fleet manager topics
    def event(self, text):
        self.events.append((time.time(), text))
        del self.events[:-200]

    def task(self, tid):
        if tid not in self.tasks:
            self.tasks[tid] = {'id': tid, 'type': '?', 'tags': [], 'status': 'QUEUED', 'robot': '', 'bids': {},
                               'winner': '', 'detail': '', 'created': time.time(), 'history': []}
            self.order.append(tid)
        return self.tasks[tid]

    def on_robot_state(self, m):
        with self.lock:
            self.robot_state[m.name] = {'name': m.name, 'mode': m.mode, 'x': m.x, 'y': m.y, 'yaw': m.yaw, 'tag': m.tag,
                                        'goal_tag': m.goal_tag, 'battery': m.battery_soc, 'task': m.active_task,
                                        'queue': list(m.queue), 'seen': time.time(), 'jack': m.jack_height}

    def on_pallets(self, m):
        with self.lock:
            self.pallets = [{'name': p.name, 'tag': p.tag, 'carried_by': p.carried_by, 'home': p.home_tag, 'drop': p.default_drop,
                             'task': p.pending_task, 'x': p.x, 'y': p.y, 'legs': list(p.leg_tags), 'seen_by': p.last_seen_by,
                             'seen_t': p.last_seen.sec + p.last_seen.nanosec * 1e-9, 'seen_xy': [p.seen_x, p.seen_y],
                             'zone': self.zone_of.get(p.tag, ''), 'drop_zone': self.zone_of.get(p.default_drop, '')}
                            for p in m.pallets]

    def on_pallet_event(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if d.get('event') in ('picked', 'placed', 'corrected', 'warning', 'rejected', 'move_end'):
            with self.lock:
                tag = f' tag {d["tag"]}' if d.get('tag', -1) >= 0 else ''
                self.event(f'pallet {d["event"]}: {d.get("pallet") or "-"}{tag} {d.get("robot") or ""} - {d.get("detail", "")}')

    def move_pallet(self, name, to_tag):
        if not self.move.wait_for_service(timeout_sec=2.0):
            return {'ok': False, 'message': 'pallet registry not running'}
        fut = self.move.call_async(MovePallet.Request(pallet=name, to_tag=int(to_tag)))
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 5.0:
            time.sleep(0.02)
        r = fut.result() if fut.done() else None
        return {'ok': bool(r and r.accepted), 'task_id': r.task_id if r else '', 'message': r.message if r else 'no answer'}

    def move_all(self, d):
        """every pallet to its default drop (or home, or the targets typed in the page), one every interval_s"""
        targets = d.get('targets') or {}
        with self.lock:
            plan = [(p['name'], int(targets.get(p['name'], p['drop'] if d.get('to') != 'home' else p['home'])))
                    for p in self.pallets]
        plan = [(n, t) for n, t in plan if t >= 0]

        def run():
            for i, (n, t) in enumerate(plan):
                r = self.move_pallet(n, t)
                with self.lock:
                    self.event(f'pallet move {n} -> tag {t}: ' + (r['task_id'] if r['ok'] else 'not sent - ' + r['message']))
                if i + 1 < len(plan):
                    time.sleep(float(d.get('interval_s', 15.0)))
        threading.Thread(target=run, daemon=True).start()
        return {'ok': True, 'message': f'{len(plan)} pallet moves, one every {float(d.get("interval_s", 15.0)):.0f} s'}

    def on_odom(self, robot, m):
        q = m.pose.pose.orientation
        self.odom[robot] = (m.pose.pose.position.x, m.pose.pose.position.y,
                            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), time.time())

    def on_nav(self, robot, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        pose, odom = d.get('pose'), self.odom.get(robot)
        if pose and odom:          # map pose of the robot = offset * odom pose; keep the offset (changes only on tag fixes)
            dyaw = pose[2] - odom[2]
            c, s_ = math.cos(dyaw), math.sin(dyaw)
            self.offset[robot] = (pose[0] - (c * odom[0] - s_ * odom[1]), pose[1] - (s_ * odom[0] + c * odom[1]), dyaw)
        with self.lock:
            self.nav[robot] = {'state': d.get('state'), 'route': d.get('route') or [], 'next': d.get('next')}

    def on_notice(self, m):
        with self.lock:
            t = self.task(m.task.id)
            t.update(type=TYPES.get(m.task.type, '?'), tags=list(m.task.tags), loops=m.task.loops, only=m.task.robot,
                     status='BIDDING', auction_start=time.time())
            self.event(f'{m.task.id}: auction opened ({t["type"]} {" -> ".join(map(str, m.task.tags))})')

    def on_bid(self, m):
        with self.lock:
            t = self.task(m.task_id)
            t['bids'][m.robot] = {'feasible': m.feasible, 'reason': m.reason, 'prev_cost': m.prev_cost, 'new_cost': m.new_cost,
                                  'added': m.new_cost - m.prev_cost, 'finish': stamp_s(m.finish_time),
                                  'soc0': m.start_soc, 'soc1': m.finish_soc, 'start_tag': m.start_tag, 'queue': m.queue_length}

    def on_assignment(self, m):
        with self.lock:
            t = self.task(m.task.id)
            t['winner'] = t['robot'] = m.robot
            self.event(f'{m.task.id}: won by {m.robot}')

    def on_task_state(self, m):
        with self.lock:
            t = self.task(m.task_id)
            s = STATUS[m.status] if m.status < len(STATUS) else '?'
            if m.robot:
                t['robot'] = m.robot
            if t['type'] == '?' and m.task_id.startswith('Charge'):
                t['type'] = 'charge (auto)'
            # adapters also report ASSIGNED with the queue order: keep the latest, but never go back from a final state
            if t['status'] not in ('COMPLETED', 'FAILED', 'CANCELLED') or s in ('COMPLETED', 'FAILED', 'CANCELLED'):
                t['status'] = s
            t['detail'] = m.detail
            t['history'].append([round(time.time(), 1), s, m.robot, m.detail])
            if s in ('ACTIVE', 'COMPLETED', 'FAILED'):
                self.event(f'{m.task_id}: {s.lower()} on {m.robot}' + (f' - {m.detail}' if s != 'ACTIVE' else ''))

    # ------------------------------------------------------------------ state for the page
    def poses(self):
        out = {}
        for r in self.robots:
            o, k = self.odom.get(r), self.offset.get(r)
            if o and k and time.time() - o[3] < 3.0:              # no odometry for 3 s: the robot is not running
                c, s_ = math.cos(k[2]), math.sin(k[2])
                out[r] = (k[0] + c * o[0] - s_ * o[1], k[1] + s_ * o[0] + c * o[1], o[2] + k[2])
        return out

    def snapshot(self):
        try:
            self.page_version = os.path.getmtime(self.page_file)
        except (AttributeError, OSError):
            pass
        poses = self.poses()
        with self.lock:
            robots = []
            for r in self.robots:
                s = dict(self.robot_state.get(r, {'name': r, 'mode': 'OFFLINE', 'battery': 0.0, 'queue': [], 'task': ''}))
                if time.time() - s.get('seen', 0) > 5.0:              # its fleet adapter is silent
                    s['mode'] = 'OFFLINE' if r not in poses else 'NO_FMS'
                if r in poses:
                    s['x'], s['y'], s['yaw'] = poses[r]
                s['colour'] = self.colours[r]
                s['route'] = self.nav.get(r, {}).get('route', [])
                s['next'] = self.nav.get(r, {}).get('next')
                s['nav'] = self.nav.get(r, {}).get('state')
                robots.append(s)
            tasks = [self.tasks[i] for i in self.order[-60:]][::-1]
            n = {k: sum(1 for t in self.tasks.values() if t['status'] == k) for k in STATUS}
            done = [t for t in self.tasks.values() if t['status'] == 'COMPLETED' and not t['id'].startswith('Charge')]
            return {'time': time.time(), 'page': self.page_version, 'robots': robots, 'tasks': tasks, 'pallets': self.pallets,
                    'events': [[round(a, 1), b] for a, b in self.events[-40:]][::-1],
                    'kpi': {'total': sum(1 for t in self.tasks.values() if not t['id'].startswith('Charge')),
                            'active': n['ACTIVE'] + n['ASSIGNED'] + n['BIDDING'] + n['QUEUED'],
                            'completed': len(done), 'failed': n['FAILED'],
                            'generator': None if not self.gen else {k: self.gen[k] for k in ('sent', 'count', 'interval_s', 'seed')}}}

    # ------------------------------------------------------------------ tasks
    def submit_task(self, d):
        t = Task()
        t.type = TYPE_IDS[d['type']]
        t.tags = [int(x) for x in d.get('tags', [])]
        t.loops = int(d.get('loops', 1))
        t.wait_s = float(d.get('wait_s', 5.0))
        t.priority = 1 if d.get('priority') else 0
        t.robot = d.get('robot', '') or ''
        if not self.submit.wait_for_service(timeout_sec=2.0):
            return {'ok': False, 'message': 'fleet manager not running (ros2 launch fms_bringup fms.launch.py)'}
        fut = self.submit.call_async(SubmitTask.Request(task=t))
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 5.0:
            time.sleep(0.02)
        r = fut.result() if fut.done() else None
        if r is None:
            return {'ok': False, 'message': 'no answer from the dispatcher'}
        with self.lock:
            self.event(f'{r.task_id}: submitted ({d["type"]} {" -> ".join(map(str, t.tags))})')
        return {'ok': r.accepted, 'task_id': r.task_id, 'message': r.message}

    def random_task(self, rng, kinds):
        tags = [k for k in self.nodes if k not in self.service_tags]
        kind = rng.choice(kinds)
        while True:
            a, b = rng.sample(tags, 2)
            if math.dist(self.nodes[a], self.nodes[b]) > 6.0:
                break
        if kind == 'patrol':
            return {'type': 'patrol', 'tags': [a, b], 'loops': 1}
        return {'type': 'delivery', 'tags': [a, b], 'wait_s': 3.0}

    def start_generator(self, d):
        self.stop_generator()
        kinds = [k for k in ('delivery', 'patrol') if d.get(k, k == 'delivery')] or ['delivery']
        g = {'count': int(d.get('count', 5)), 'interval_s': float(d.get('interval_s', 10.0)),
             'seed': int(d.get('seed', 1)), 'sent': 0, 'stop': threading.Event()}
        self.gen = g
        rng = random.Random(g['seed'])

        def run():
            while g['sent'] < g['count'] and not g['stop'].is_set():
                self.submit_task(self.random_task(rng, kinds))
                g['sent'] += 1
                g['stop'].wait(g['interval_s'])
            with self.lock:
                self.event(f'generator finished: {g["sent"]} tasks (seed {g["seed"]})')
        threading.Thread(target=run, daemon=True).start()
        with self.lock:
            self.event(f'generator: {g["count"]} {"/".join(kinds)} tasks, one every {g["interval_s"]:.0f} s, seed {g["seed"]}')
        return {'ok': True}

    def stop_generator(self):
        if self.gen:
            self.gen['stop'].set()
        return {'ok': True}

    # ------------------------------------------------------------------ system parts (start / stop / live status)
    def live(self):
        """what is running right now, from the ROS graph - also parts started by hand in a terminal"""
        names = [(n, ns) for n, ns in self.get_node_names_and_namespaces()]
        count = lambda name: sum(1 for n, _ in names if n == name)
        has = lambda name: any(n == name for n, _ in names)
        nr = len(self.robots)
        return {'sim': (self.count_publishers('/clock') > 0, 'clock running' if self.count_publishers('/clock') else 'no /clock'),
                'nav': (count('tag_navigator') > 0, f'{count("tag_navigator")}/{nr} navigators'),
                'traffic': (has('fms_traffic_manager'), 'running' if has('fms_traffic_manager') else 'not running'),
                'adapters': (count('fleet_adapter') > 0, f'{count("fleet_adapter")}/{nr} adapters'),
                'dispatcher': (has('fms_dispatcher'), 'running' if has('fms_dispatcher') else 'not running'),
                'pallets': (has('fms_pallet_registry'), 'running' if has('fms_pallet_registry') else 'not running'),
                'rviz': (any(n.startswith('rviz') for n, _ in names), '')}

    def system(self):
        live = self.live()
        out = []
        for pid, label, cmd in PARTS:
            p = self.procs.get(pid)
            managed = p is not None and p.poll() is None
            up, detail = live[pid]
            state = 'running' if (managed or up) else ('exited (%d)' % p.returncode if p is not None else 'stopped')
            out.append({'id': pid, 'label': label, 'cmd': ' '.join(cmd), 'state': state, 'managed': managed,
                        'elsewhere': up and not managed, 'detail': detail})
        return {'parts': out, 'starting': self.starting}

    def start_part(self, pid):
        cmd = next((c for i, _, c in PARTS if i == pid), None)
        if cmd is None:
            return {'ok': False, 'message': f'unknown part {pid}'}
        p = self.procs.get(pid)
        # the ROS graph keeps listing stopped nodes for a while: right after our own stop, trust the process list
        recently_stopped = time.time() - self.stopped_at.get(pid, 0.0) < 20.0
        if (p is not None and p.poll() is None) or (self.live()[pid][0] and not recently_stopped):
            return {'ok': True, 'message': f'{pid} already running'}
        log = open(os.path.join(LOG_DIR, f'{pid}.log'), 'w')
        self.procs[pid] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                           start_new_session=True)
        with self.lock:
            self.event(f'system: started {pid} ({" ".join(cmd)})')
        return {'ok': True, 'message': f'{pid} started'}

    def stop_part(self, pid):
        p = self.procs.get(pid)
        if p is None or p.poll() is not None:
            return {'ok': False, 'message': f'{pid} was not started from the dashboard (stop it in its terminal)'}
        for sig, wait in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            try:
                p.wait(timeout=wait)
                break
            except subprocess.TimeoutExpired:
                continue
        self.procs.pop(pid, None)                         # stopped on purpose: shown as 'stopped', not as a crash
        self.stopped_at[pid] = time.time()
        with self.lock:
            self.event(f'system: stopped {pid}')
        return {'ok': True, 'message': f'{pid} stopped'}

    def start_all(self):
        if self.starting:
            return {'ok': False, 'message': 'already starting'}
        self.starting = True

        def wait_for(check, timeout):
            t0 = time.time()
            while time.time() - t0 < timeout and not check():
                time.sleep(1.0)

        def run():
            try:
                self.start_part('sim')
                wait_for(lambda: self.live()['sim'][0], 180)
                time.sleep(8.0)                          # robots spawned and sensors running
                self.start_part('nav')
                wait_for(lambda: self.live()['nav'][1].startswith(f'{len(self.robots)}/'), 120)
                time.sleep(10.0)                         # localised on their dock tags
                for pid in ('traffic', 'pallets', 'adapters', 'dispatcher'):
                    self.start_part(pid)
                    time.sleep(2.0)
                with self.lock:
                    self.event('system: all parts started')
            finally:
                self.starting = False
        threading.Thread(target=run, daemon=True).start()
        return {'ok': True, 'message': 'starting all parts in order'}

    def stop_all(self):
        for pid, _, _ in reversed(PARTS):
            if pid in self.procs and self.procs[pid].poll() is None:
                self.stop_part(pid)
        return {'ok': True, 'message': 'stopped every part started from the dashboard'}

    def log_tail(self, pid, n=60):
        try:
            return ''.join(open(os.path.join(LOG_DIR, f'{pid}.log'), errors='replace').readlines()[-n:])
        except OSError:
            return '(no log: this part was not started from the dashboard - see its terminal)'

    # ------------------------------------------------------------------ cameras (subscribed only while watched)
    def camera_jpeg(self, robot, cam):
        key = (robot, cam)
        with self.cam_lock:
            c = self.cams.get(key)
            if c is None:
                c = {'jpeg': None, 'frame': None, 'last_use': time.time()}
                c['sub'] = self.create_subscription(Image, f'/{robot}/{CAMS[cam]}',
                                                    lambda m, c=c: c.__setitem__('frame', m), qos_profile_sensor_data)
                self.cams[key] = c
            c['last_use'] = time.time()
            m, c['frame'] = c['frame'], None
        if m is not None:
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            if m.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                c['jpeg'] = buf.tobytes()
        return c['jpeg']

    def drop_idle_cameras(self):
        with self.cam_lock:
            for key in [k for k, c in self.cams.items() if time.time() - c['last_use'] > 3.0]:
                self.destroy_subscription(self.cams.pop(key)['sub'])


def make_handler(node, static_dir):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send(self, code, body, ctype='application/json'):
            if isinstance(body, (dict, list)):
                body = json.dumps(body).encode()
            elif isinstance(body, str):
                body = body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            p = self.path.split('?')[0]
            if p in ('/', '/index.html'):
                return self.send(200, open(os.path.join(static_dir, 'index.html'), 'rb').read(), 'text/html; charset=utf-8')
            if p == '/api/map':
                return self.send(200, node.map)
            if p == '/api/state':
                return self.send(200, node.snapshot())
            if p == '/api/system':
                return self.send(200, node.system())
            if p == '/api/system/log':
                pid = (self.path.split('id=') + [''])[1].split('&')[0]
                return self.send(200, node.log_tail(pid), 'text/plain; charset=utf-8')
            parts = p.strip('/').split('/')
            if len(parts) == 3 and parts[0] == 'stream' and parts[1] in node.robots and parts[2] in CAMS:
                return self.stream(parts[1], parts[2])
            if len(parts) == 3 and parts[0] == 'snap' and parts[1] in node.robots and parts[2] in CAMS:
                return self.snap(parts[1], parts[2])
            self.send(404, {'error': 'not found'})

        def snap(self, robot, cam):
            # one JPEG (the page reloads it): browsers allow only 6 connections per site, 5 open MJPEG streams would block the page
            t0 = time.time()
            jpeg = node.camera_jpeg(robot, cam)
            while jpeg is None and time.time() - t0 < 1.5:
                time.sleep(0.05)
                jpeg = node.camera_jpeg(robot, cam)
            if jpeg is None:
                return self.send(503, {'error': 'no image yet'})
            self.send(200, jpeg, 'image/jpeg')

        def stream(self, robot, cam):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                while True:
                    jpeg = node.camera_jpeg(robot, cam)
                    if jpeg:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                    time.sleep(0.2)                                  # 5 frames per second is enough to watch
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            try:
                d = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or b'{}')
            except ValueError:
                return self.send(400, {'ok': False, 'message': 'bad JSON'})
            if self.path == '/api/task':
                if d.get('type') not in TYPE_IDS:
                    return self.send(400, {'ok': False, 'message': 'type must be delivery, patrol, goto or charge'})
                return self.send(200, node.submit_task(d))
            if self.path == '/api/pallet/move':
                return self.send(200, node.move_pallet(d.get('pallet', ''), d.get('to_tag', -1)))
            if self.path == '/api/pallet/all':
                return self.send(200, node.move_all(d))
            if self.path == '/api/generate':
                return self.send(200, node.start_generator(d))
            if self.path == '/api/generate/stop':
                return self.send(200, node.stop_generator())
            if self.path == '/api/system/start':
                return self.send(200, node.start_all() if d.get('all') else node.start_part(d.get('id', '')))
            if self.path == '/api/system/stop':
                return self.send(200, node.stop_all() if d.get('all') else node.stop_part(d.get('id', '')))
            self.send(404, {'ok': False, 'message': 'not found'})
    return Handler


def main():
    rclpy.init()
    node = Dashboard()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    static_dir = os.path.join(get_package_share_directory('fms_dashboard'), 'static')
    node.page_file = os.path.realpath(os.path.join(static_dir, 'index.html'))
    node.page_version = os.path.getmtime(os.path.realpath(os.path.join(static_dir, 'index.html')))
    server = ThreadingHTTPServer((node.host, node.port), make_handler(node, static_dir))
    server.daemon_threads = True
    node.get_logger().info(f'dashboard on http://localhost:{node.port}  ({len(node.robots)} robots, {len(node.nodes)} tags)')
    signal.signal(signal.SIGTERM, lambda *_: threading.Thread(target=server.shutdown, daemon=True).start())
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    server.shutdown()
    node.stop_all()                                      # parts started from the dashboard stop with it
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
