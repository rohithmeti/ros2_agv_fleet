"""Lidar safety gate between the navigator and the wheels.

In : /cmd_vel_nav (Twist, from the navigator), /scan (LaserScan), TF scan frame -> base, /agv/under_pallet (Bool, fleet manager),
     /agv/carrying (Bool, fleet manager: a pallet is on the lift plate)
Out: /cmd_vel (filtered), /agv/obstacle (Bool), /agv/obstacle_distance (Float64: m from the front of the footprint to the
     obstacle it stopped for, -1 = none), /agv/pallet_slip (Bool, True when the carried pallet is not where it should be),
     /agv/safety_viz (footprint + front stop zone for RViz)

Carrying a pallet the footprint is the pallet (0.82 m square, half `pallet_half`): the corridor ahead is as wide as the
pallet, the turning check sweeps the pallet, turns are slower (max_angular_loaded, angular_accel_loaded) so the pallet does
not slide on the plate, and the pallet's own four legs (at +-pallet_leg_xy around the robot centre) are ignored.
pallet_slip when the pallet is not where it belongs: something inside its own square (a leg out of place), or neither of
its two front legs seen at their corners together for `leg_missing_time` (it turned on the plate or fell off).

Footprint = the robot body rectangle (0.40 x 0.30 m, centred on base_footprint, from the URDF) + padding.
 * driving forward : a corridor as wide as the footprint ahead of the nose; length = braking distance
                     (margin + v*latency + v^2/2a). Obstacle inside -> v = 0, inside the slow band -> v scaled down.
 * rotating        : the footprint is swept by the commanded rotation; a scan point in the swept area blocks rotation.
 * speed is capped (max_linear 0.8 m/s, max_angular 1.4 rad/s; carrying 0.6 rad/s) so the braking distance stays small
 * no scan / no command for a while -> stop (fail-safe).
"""
import math
import numpy as np
import signal

import rclpy
import rclpy.executors
import rclpy.signals
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64
from visualization_msgs.msg import Marker, MarkerArray
from .geom import tf_to_mat


class SafetyStop(Node):
    def __init__(self):
        super().__init__('safety_stop')
        p = self.declare_parameter
        self.hl = p('footprint_length', 0.40).value / 2             # half length (x)
        self.hw = p('footprint_width', 0.30).value / 2              # half width (y)
        self.pad_side = p('padding_side', 0.05).value               # extra clearance each side while driving
        self.pad_rot = p('padding_rotate', 0.03).value
        self.margin = p('brake_margin', 0.08).value                 # stop this far from the obstacle (beyond the nose)
        self.decel = p('decel', 0.6).value
        self.latency = p('latency', 0.25).value
        self.slow_band = p('slow_band', 0.40).value
        self.max_range = p('max_range', 3.0).value
        self.v_cap = p('max_linear', 0.8).value                     # speed caps: Gazebo's keyboard panel can ask for >1.5 m/s,
        self.w_cap = p('max_angular', 1.4).value                    # whose braking distance (v^2/2a) would exceed 2 m
        self.scan_timeout = p('scan_timeout', 0.5).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.base = p('base_frame', 'base_footprint').value
        # standing under a pallet (told by the fleet manager, agv/under_pallet): its four legs are a ring around the robot
        # centre; scan points in that ring are ignored, so the robot can turn and drive out from under the pallet
        self.leg_ring = (p('pallet_leg_ring_min', 0.42).value, p('pallet_leg_ring_max', 0.68).value)
        self.under_pallet_t = None
        self.pallet_half = p('pallet_half', 0.41).value              # carried pallet stand 0.82 m
        self.leg_xy = p('pallet_leg_xy', 0.39).value                 # its leg centres at (+-, +-) this from the robot centre
        # scan points this close to a leg centre are the leg: the lidar sees the leg's near face (2-3 cm off its centre) and a
        # robot docked 5 deg skewed has its legs 5 cm off the corners; a real slip moves them far more (30 deg: 28 cm)
        self.leg_mask = p('pallet_leg_mask', 0.13).value
        self.w_cap_loaded = p('max_angular_loaded', 0.6).value       # [rad/s] (1.0 with hard acceleration slid a pallet)
        self.w_acc_loaded = p('angular_accel_loaded', 0.8).value     # [rad/s^2]
        self.leg_missing_time = p('leg_missing_time', 0.6).value     # [s] 3 scans at 5 Hz
        self.carry_t, self.slip, self.w_prev, self.legs_seen_t = None, False, 0.0, None
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self, spin_thread=True)
        self.pts = np.zeros((0, 2))
        self.scan_t = None
        self.cmd, self.cmd_t = Twist(), None
        self.blocked = False
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel_nav', self.on_cmd, 10)
        self.create_subscription(Bool, 'agv/under_pallet',
                                 lambda m: setattr(self, 'under_pallet_t', self.get_clock().now() if m.data else None), 10)
        self.create_subscription(Bool, 'agv/carrying',
                                 lambda m: setattr(self, 'carry_t', self.get_clock().now() if m.data else None), 10)
        self.obs_d = self.create_publisher(Float64, 'agv/obstacle_distance', 10)
        self.slip_pub = self.create_publisher(Bool, 'agv/pallet_slip', 10)
        self.out = self.create_publisher(Twist, 'cmd_vel', 10)
        self.obs = self.create_publisher(Bool, 'agv/obstacle', 10)
        self.viz = self.create_publisher(MarkerArray, 'agv/safety_viz', 1)
        self.create_timer(0.05, self.step)

    def on_scan(self, m):
        try:
            T = tf_to_mat(self.buf.lookup_transform(self.base, m.header.frame_id, Time()))
        except Exception:
            return
        r = np.asarray(m.ranges, np.float64)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min) & (r < min(m.range_max, self.max_range))
        r, a = r[ok], a[ok]
        xyz = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r), np.ones_like(r)])
        q = T @ xyz
        pts = q[:2].T
        if self.under_pallet_t is not None and (self.get_clock().now() - self.under_pallet_t).nanoseconds * 1e-9 < 1.0:
            d = np.hypot(pts[:, 0], pts[:, 1])
            pts = pts[(d < self.leg_ring[0]) | (d > self.leg_ring[1])]
        slip = False
        if self.carrying():
            L = self.leg_xy
            legs = np.array([[L, L], [L, -L], [-L, L], [-L, -L]])
            near_leg = np.min(np.hypot(pts[:, None, 0] - legs[None, :, 0], pts[:, None, 1] - legs[None, :, 1]), axis=1) < self.leg_mask
            now = self.get_clock().now()
            d_front = [np.hypot(pts[:, 0] - L, pts[:, 1] - s) for s in (L, -L)]
            if all(int((d < self.leg_mask).sum()) > 0 for d in d_front) or self.legs_seen_t is None:
                self.legs_seen_t = now                             # both front legs at their corners (or carrying just began);
                                                                   # a stand left behind never shows both there at once
            missing = (now - self.legs_seen_t).nanoseconds * 1e-9 > self.leg_missing_time
            pts = pts[~near_leg]                                    # its own legs, where they belong
            inside = (np.abs(pts[:, 0]) < self.pallet_half + 0.02) & (np.abs(pts[:, 1]) < self.pallet_half + 0.02)
            slip = int(inside.sum()) >= 3 or missing               # a leg out of place, or the pallet is not there
        else:
            self.legs_seen_t = None
        if slip != self.slip:
            self.get_logger().error('carried pallet slipped: its legs are not at the corners of the plate') if slip else \
                self.get_logger().info('carried pallet back in place')
        self.slip = slip
        if slip:
            self.slip_pub.publish(Bool(data=True))
        self.pts = pts
        self.scan_t = self.get_clock().now()

    def carrying(self):
        return self.carry_t is not None and (self.get_clock().now() - self.carry_t).nanoseconds * 1e-9 < 1.0

    def half_size(self):
        """(half length, half width) of the footprint: the robot, or the pallet it carries"""
        if self.carrying():
            return max(self.hl, self.pallet_half), max(self.hw, self.pallet_half)
        return self.hl, self.hw

    def on_cmd(self, m):
        self.cmd, self.cmd_t = m, self.get_clock().now()

    # ---------- the gate ----------
    def front_distance(self):
        """distance from the nose to the nearest point inside the footprint-wide corridor ahead (inf if none)"""
        P = self.pts
        hl, hw = self.half_size()
        sel = P[(P[:, 0] > 0) & (np.abs(P[:, 1]) < hw + self.pad_side)]
        return float(sel[:, 0].min() - hl) if len(sel) else math.inf

    def rotation_blocked(self, w):
        """does rotating by up to ~12 deg in the commanded direction sweep the (padded) footprint over a scan point?"""
        P = self.pts
        hl, hw = self.half_size()
        P = P[np.hypot(P[:, 0], P[:, 1]) < math.hypot(hl, hw) + self.pad_rot + 0.05]
        if not len(P):
            return False
        s = 1.0 if w > 0 else -1.0
        for d in (0.0, 0.05, 0.10, 0.20):                          # rotate the points back by d in the turn direction
            c, sn = math.cos(-s * d), math.sin(-s * d)
            x, y = c * P[:, 0] - sn * P[:, 1], sn * P[:, 0] + c * P[:, 1]
            if np.any((np.abs(x) < hl + self.pad_rot) & (np.abs(y) < hw + self.pad_rot)):
                return True
        return False

    def step(self):
        now = self.get_clock().now()
        out, why = Twist(), ''
        scan_ok = self.scan_t is not None and (now - self.scan_t).nanoseconds * 1e-9 < self.scan_timeout
        cmd_ok = self.cmd_t is not None and (now - self.cmd_t).nanoseconds * 1e-9 < self.cmd_timeout
        v, w = (self.cmd.linear.x, self.cmd.angular.z) if cmd_ok else (0.0, 0.0)
        v = max(-self.v_cap, min(self.v_cap, v))
        w = max(-self.w_cap, min(self.w_cap, w))
        if self.carrying():                                        # gentle turns: the pallet rides on the plate by friction
            w = max(-self.w_cap_loaded, min(self.w_cap_loaded, w))
            dw = self.w_acc_loaded * 0.05
            w = max(self.w_prev - dw, min(self.w_prev + dw, w))
        stop_d = self.margin + abs(v) * self.latency + v * v / (2 * self.decel)
        obstacle_d = -1.0
        if not scan_ok:
            if cmd_ok and (v or w):
                why = 'no lidar data'
            v = w = 0.0
        else:
            if v > 0:
                d = self.front_distance()
                if d <= stop_d:
                    v, why, obstacle_d = 0.0, f'obstacle {d:.2f} m ahead', d
                elif d < stop_d + self.slow_band * min(1.0, v / 0.3):      # the slow band is for braking from speed:
                    v *= (d - stop_d) / (self.slow_band * min(1.0, v / 0.3))  # a robot creeping (centring) is not held
                    if v < 0.05 * min(self.cmd.linear.x, self.v_cap):                # crawling to a halt = blocked
                        why, obstacle_d = f'obstacle {d:.2f} m ahead', d
            elif v < 0:                                            # no rear scan guarantee: allow only creeping
                v = max(v, -0.05)
            if w != 0.0 and self.rotation_blocked(w):
                w, why = 0.0, why or 'obstacle in the turning area'
        if self.slip:
            v, w, why = 0.0, 0.0, 'carried pallet slipped'
        self.w_prev = w
        out.linear.x, out.angular.z = float(v), float(w)
        self.obs_d.publish(Float64(data=float(obstacle_d)))
        self.out.publish(out)
        blocked = bool(why)
        self.obs.publish(Bool(data=blocked))
        if blocked != self.blocked or blocked:
            if blocked != self.blocked:
                self.get_logger().warn(f'STOP: {why}') if blocked else self.get_logger().info('path clear')
        self.blocked = blocked
        self.draw(stop_d if v >= 0 else 0.0, blocked)

    def draw(self, stop_d, blocked):
        ma = MarkerArray()

        def box(ns, i, x0, x1, hw, rgb):
            m = Marker(type=Marker.LINE_STRIP, ns=ns, id=i)
            m.header.frame_id, m.scale.x = self.base, 0.02
            m.frame_locked = True
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 1.0)
            m.points = [Point(x=x0, y=-hw, z=0.3), Point(x=x1, y=-hw, z=0.3), Point(x=x1, y=hw, z=0.3),
                        Point(x=x0, y=hw, z=0.3), Point(x=x0, y=-hw, z=0.3)]
            return m
        hl, hw = self.half_size()
        ma.markers.append(box('footprint', 0, -hl, hl, hw, (0.2, 0.6, 1.0)))
        zone = (1.0, 0.1, 0.1) if blocked else (0.1, 0.9, 0.2)
        ma.markers.append(box('stop_zone', 1, hl, hl + max(stop_d, 0.05), hw + self.pad_side, zone))
        self.viz.publish(ma)


def _interrupt(*_):
    raise KeyboardInterrupt


def main():
    # handle Ctrl+C / SIGTERM ourselves, so the context is still valid for the final stop command below
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = SafetyStop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Gazebo's diff drive (and many motor drivers) keep the last command: on exit, stop the wheels explicitly,
        # otherwise a robot stopped mid-drive keeps driving blind
        for _ in range(3):
            node.out.publish(Twist())
        node.tfl.executor.shutdown()                     # stop the TF thread before the context goes away
        node.destroy_node()
        rclpy.try_shutdown()
