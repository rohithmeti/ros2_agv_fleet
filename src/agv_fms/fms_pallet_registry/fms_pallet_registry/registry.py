"""agv_fms pallet registry: knows where every pallet is and logs every pick-up and drop.

* Start: every pallet stands on its home tag (agv_fleet config/pallets.yaml -> tag map `pallets:`), like in the world.
* Pick-up / drop: the fleet adapters report each finished lift / lower (/fms/jack_event, with the tag and the pallet leg
  tags the robot's front camera saw on the way in). LIFTED at tag T -> the pallet that stood on T is now carried by that
  robot; its identity is checked against the leg tags seen (its two AprilTags). LOWERED at tag T -> it stands on T.
* Tracking by tag: every robot's front camera that sees a pallet leg tag updates that pallet's "last seen" (robot, time,
  map position from the robot pose + camera mount + the tag in the image).
* Move requests (/fms/move_pallet): pallet must be standing and not already being moved, the target must be a pallet place
  (a place of a pallet zone or a pallet's home: a pallet standing on a lane would block every robot carrying a pallet),
  free of pallets and of other moves -> a delivery task (pickup = its tag, dropoff = target) goes to the dispatcher.
* Every drop is logged with where the robot (= the pallet's centre, it docks centred) put it: cm from the tag, heading.
* Log: every event to the terminal, to /fms/pallet_events (String) and to a CSV file (`log_file`).
In : /fms/jack_event, /fms/robot_state, /fms/task_state, /agvN/agv/tag_detections
Out: /fms/pallets (PalletStates, latched), /fms/pallet_events, /fms/task_request; service /fms/move_pallet
"""
import csv
import json
import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from fms_msgs.msg import JackEvent, PalletState, PalletStates, RobotState, Task, TaskState
from fms_msgs.srv import MovePallet

FINAL = (TaskState.COMPLETED, TaskState.FAILED, TaskState.CANCELLED)


class PalletRegistry(Node):
    def __init__(self):
        super().__init__('fms_pallet_registry')
        p = self.declare_parameter
        fleet = yaml.safe_load(open(os.path.join(get_package_share_directory('agv_fleet'), 'config', 'fleet.yaml')))
        default_map = os.path.join(get_package_share_directory('agv_tag_nav'), 'config', fleet['tag_map'])
        tag_map = yaml.safe_load(open(p('tag_map_file', default_map).value))
        self.log_file = os.path.expanduser(p('log_file', '~/.ros/fms_pallet_log.csv').value)
        self.wait_s = p('wait_s', 2.0).value                       # seconds at pickup and dropoff of a move task
        # front camera mount on the robot (agv_01.urdf.xacro): position and downward pitch, for "last seen" positions
        self.cam_x, self.cam_z, self.cam_pitch = p('camera_x', 0.318).value, p('camera_z', 0.17).value, p('camera_pitch', 0.6109).value
        self.nodes = {int(k): (float(v['x']), float(v['y'])) for k, v in tag_map['nodes'].items()}
        items = (tag_map.get('pallets') or {}).get('items') or {}
        self.pallets = {}
        self.leg = {}                                              # leg tag id -> pallet name
        for name, it in items.items():
            self.pallets[name] = {'tag': int(it['tag']), 'home': int(it['tag']), 'drop': int(it.get('drop', -1)),
                                  'carried_by': '', 'pending': '', 'pending_to': -1, 'pending_t': 0.0, 'acked': False,
                                  'legs': list(it['leg_tags']),
                                  'seen_by': '', 'seen_t': None, 'seen_xy': (0.0, 0.0)}
            for t in it['leg_tags']:
                self.leg[int(t)] = name
        self.places = {int(c) for z in (tag_map.get('zones') or {}).values() for c in z['cells']} | \
            {q['home'] for q in self.pallets.values()}            # where a pallet may stand
        self.robots = {}                                           # name -> (x, y, yaw)
        self.count = 0

        rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PalletStates, '/fms/pallets',
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                    durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.events = self.create_publisher(String, '/fms/pallet_events', rel)
        self.tasks = self.create_publisher(Task, '/fms/task_request', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(JackEvent, '/fms/jack_event', self.on_jack, rel)
        self.create_subscription(TaskState, '/fms/task_state', self.on_task, rel)
        self.create_subscription(RobotState, '/fms/robot_state', lambda m: self.robots.__setitem__(m.name, (m.x, m.y, m.yaw)), 10)
        for r in fleet['robots']:
            self.create_subscription(String, f'/{r}/agv/tag_detections', lambda m, r=r: self.on_tags(r, m), 10)
        self.create_service(MovePallet, '/fms/move_pallet', self.on_move)
        self.create_timer(1.0, self.publish)
        self.create_timer(2.0, self.check_lost)
        new = not os.path.exists(self.log_file)
        os.makedirs(os.path.dirname(self.log_file), exist_ok=True)
        self.csv = open(self.log_file, 'a', newline='')
        self.writer = csv.writer(self.csv)
        if new:
            self.writer.writerow(['wall_time', 'sim_time', 'event', 'pallet', 'tag', 'robot', 'task', 'detail'])
        self.log('start', '', -1, '', '', f'{len(self.pallets)} pallets: ' +
                 ', '.join(f'{n}@{q["tag"]}' for n, q in self.pallets.items()))
        self.publish()

    # ------------------------------------------------------------------ log
    def log(self, event, pallet, tag, robot, task, detail):
        line = f'{event:9s} {pallet or "-":9s} tag {tag if tag >= 0 else "-":>4} {robot or "-":5s} {task or "-":14s} {detail}'
        self.get_logger().info(line)
        self.events.publish(String(data=json.dumps({'t': time.time(), 'event': event, 'pallet': pallet, 'tag': tag,
                                                    'robot': robot, 'task': task, 'detail': detail})))
        self.writer.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), f'{self.get_clock().now().nanoseconds * 1e-9:.1f}',
                              event, pallet, tag, robot, task, detail])
        self.csv.flush()

    # ------------------------------------------------------------------ state
    def at_tag(self, tag):
        return next((n for n, q in self.pallets.items() if q['tag'] == tag and not q['carried_by']), None)

    def publish(self):
        out = PalletStates(stamp=self.get_clock().now().to_msg())
        for n, q in self.pallets.items():
            s = PalletState(name=n, tag=q['tag'], carried_by=q['carried_by'], home_tag=q['home'], default_drop=q['drop'],
                            pending_task=q['pending'], leg_tags=q['legs'], last_seen_by=q['seen_by'])
            if q['carried_by'] and q['carried_by'] in self.robots:
                s.x, s.y = self.robots[q['carried_by']][:2]
            elif q['tag'] in self.nodes:
                s.x, s.y = self.nodes[q['tag']]
            if q['seen_t'] is not None:
                s.last_seen = q['seen_t']
                s.seen_x, s.seen_y = q['seen_xy']
            out.pallets.append(s)
        self.pub.publish(out)

    # ------------------------------------------------------------------ pick-up / drop
    def on_jack(self, m):
        seen = sorted({self.leg[t] for t in m.seen_tags if t in self.leg})
        if m.event == JackEvent.LIFTED:
            expected = self.at_tag(m.tag)
            if expected is None and len(seen) == 1 and not self.pallets[seen[0]]['carried_by']:
                expected = seen[0]                                 # the registry was wrong: the camera knows better
                self.log('corrected', expected, m.tag, m.robot, m.task_id,
                         f'registry had it at tag {self.pallets[expected]["tag"]}; leg tags seen here')
            if expected is None:
                return self.log('warning', '', m.tag, m.robot, m.task_id, 'lifted where no pallet stands (empty jack)')
            q = self.pallets[expected]
            ids = [t for t in m.seen_tags if self.leg.get(t) == expected]
            check = (f'identified by leg tags {ids}' if ids else
                     f'NOT confirmed: camera saw {seen}' if seen else 'not confirmed by camera (no leg tag seen)')
            q['carried_by'], q['tag'] = m.robot, -1
            self.log('picked', expected, m.tag, m.robot, m.task_id, check)
        else:
            name = next((n for n, q in self.pallets.items() if q['carried_by'] == m.robot), None)
            if name is None:
                return self.log('warning', '', m.tag, m.robot, m.task_id, 'lowered without a pallet on board')
            q = self.pallets[name]
            q['carried_by'], q['tag'] = '', m.tag
            where = ''
            if m.robot in self.robots and m.tag in self.nodes:
                rx, ry, ryaw = self.robots[m.robot]
                tx, ty = self.nodes[m.tag]
                where = f'{math.hypot(rx - tx, ry - ty) * 100:.1f} cm from the tag, heading {math.degrees(ryaw):.1f} deg; '
            self.log('placed', name, m.tag, m.robot, m.task_id, where + f'home {q["home"]}'
                     + ('' if m.tag in self.places else ' - NOT a pallet place'))
        self.publish()

    def check_lost(self):
        """a move the dispatcher never acknowledged (it was not running) is dropped, so the pallet can be moved again"""
        for n, q in self.pallets.items():
            if q['pending'] and not q['acked'] and time.time() - q['pending_t'] > 10.0:
                self.log('move_lost', n, q['tag'], '', q['pending'], 'the dispatcher did not take the task (not running?)')
                q['pending'], q['pending_to'] = '', -1
                self.publish()

    def on_task(self, m):
        for n, q in self.pallets.items():
            if q['pending'] == m.task_id:
                q['acked'] = True
            if q['pending'] == m.task_id and m.status in FINAL:
                if m.status != TaskState.COMPLETED:
                    self.log('move_end', n, q['tag'], m.robot, m.task_id, f'task {("failed", "cancelled")[m.status == TaskState.CANCELLED]}: {m.detail}')
                q['pending'], q['pending_to'] = '', -1
                self.publish()

    # ------------------------------------------------------------------ tracking by leg tags
    def on_tags(self, robot, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if d.get('cam') != 'front' or robot not in self.robots:
            return
        rx, ry, ryaw = self.robots[robot]
        for t in d.get('tags', []):
            name = self.leg.get(t.get('id'))
            if name is None or 'xyz' not in t:
                continue
            ox, oy, oz = t['xyz']                                  # optical frame: x right, y down, z forward
            f, left, up = oz, -ox, -oy                             # camera body frame
            c, s = math.cos(self.cam_pitch), math.sin(self.cam_pitch)
            bx, by = self.cam_x + c * f + s * up, left             # robot frame (camera pitched down)
            q = self.pallets[name]
            q['seen_by'] = robot
            q['seen_t'] = self.get_clock().now().to_msg()
            q['seen_xy'] = (rx + math.cos(ryaw) * bx - math.sin(ryaw) * by, ry + math.sin(ryaw) * bx + math.cos(ryaw) * by)

    # ------------------------------------------------------------------ move requests
    def on_move(self, req, res):
        q = self.pallets.get(req.pallet)
        to = req.to_tag if req.to_tag >= 0 else (q['drop'] if q else -1)
        why = ('unknown pallet ' + req.pallet if q is None else
               f'{req.pallet} has no default drop place - give a tag' if to < 0 else
               f'tag {to} does not exist' if to not in self.nodes else
               f'tag {to} is not a pallet place (a pallet on a lane would block robots carrying pallets)' if to not in self.places else
               f'{req.pallet} is being carried by {q["carried_by"]}' if q['carried_by'] else
               f'{req.pallet} already has a move on its way ({q["pending"]})' if q['pending'] else
               f'{req.pallet} already stands on tag {to}' if q['tag'] == to else
               f'tag {to} is taken by {self.at_tag(to)}' if self.at_tag(to) else
               f'tag {to} is the target of another move' if any(o['pending_to'] == to for o in self.pallets.values()) else '')
        if why:
            res.accepted, res.message = False, why
            self.log('rejected', req.pallet, to, req.robot, '', why)
            return res
        self.count += 1
        tid = f'move_{req.pallet}_{self.count}'
        self.tasks.publish(Task(id=tid, type=Task.DELIVERY, tags=[q['tag'], to], wait_s=self.wait_s, robot=req.robot))
        q['pending'], q['pending_to'], q['pending_t'], q['acked'] = tid, to, time.time(), False
        res.accepted, res.task_id, res.message = True, tid, f'{req.pallet}: tag {q["tag"]} -> {to}'
        self.log('move', req.pallet, q['tag'], req.robot, tid, f'to tag {to}')
        self.publish()
        return res


def main():
    rclpy.init()
    node = PalletRegistry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.csv.close()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
