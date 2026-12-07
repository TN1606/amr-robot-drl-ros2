#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AMR Robot Dashboard - backend.

Mot tien trinh duy nhat quan ly ca he thong:
  - Khoi dong base_controller (ESP32) + sllidar (RPLIDAR A1) + static TF
  - Bat/tat slam_toolbox (che do SLAM) va AI navigator (che do AI)
  - Dang /scan, /map, /odom len trinh duyet qua Server-Sent Events
  - Nhan lenh dieu khien tay, E-STOP, luu map, tai log CSV

Chay:  ./run_dashboard.sh          (da source ROS 2 humble)
Mo :   http://<ip-pi>:8080
"""

import base64
import faulthandler
import io
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np
from PIL import Image

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.timer import Timer
from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_ros import StaticTransformBroadcaster

from flask import Flask, Response, jsonify, request, send_from_directory

# --------------------------------------------------------------------------- paths
BASE = os.path.dirname(os.path.realpath(__file__))
MAP_DIR = os.path.join(BASE, 'maps')
LOG_DIR = os.path.join(BASE, 'logs')
STATIC_DIR = os.path.join(BASE, 'static')
for d in (MAP_DIR, LOG_DIR, STATIC_DIR):
    os.makedirs(d, exist_ok=True)

WS_SRC = os.path.expanduser('~/ros2_ws')
SLAM_CONFIG = os.path.join(
    WS_SRC, 'install/robot_base_controller/share/robot_base_controller/launch/slam_config.yaml')
NAV_SCRIPT = os.path.expanduser('~/ros2_node_ai_navigator.py')
ONNX_MODEL = os.path.expanduser('~/amr_policy.onnx')

# --------------------------------------------------------------------------- tuning
WHEEL_RADIUS = 0.0325
WHEEL_SEPARATION = 0.180
MAX_LIDAR = 3.5          # m, giong tham so cua AI navigator
FRONT_RAYS = (10, 11, 12, 13, 14)
TELE_HZ = 10.0
MAP_HZ = 2.0
MANUAL_TIMEOUT = 0.6     # s khong co lenh tay -> dung
CMD_HZ = 20.0
MANUAL_PROTOCOL = 'manual-v2'

app = Flask(__name__, static_folder=STATIC_DIR, static_url_path='')
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0


# --------------------------------------------------------------------------- SSE hub
class Hub:
    """Phat du lieu toi tat ca client SSE dang mo."""

    def __init__(self):
        self._clients = set()
        self._lock = threading.Lock()

    def register(self):
        q = queue.Queue(maxsize=60)
        with self._lock:
            self._clients.add(q)
        return q

    def unregister(self, q):
        with self._lock:
            self._clients.discard(q)

    def publish(self, event, data):
        with self._lock:
            clients = list(self._clients)
        for q in clients:
            try:
                q.put_nowait((event, data))
            except queue.Full:
                pass

    def count(self):
        with self._lock:
            return len(self._clients)


HUB = Hub()


# --------------------------------------------------------------------------- process manager
class Proc:
    """Mot tien trinh con (slam_toolbox / AI navigator)."""

    def __init__(self, name, argv, cwd=None):
        self.name = name
        self.argv = argv
        self.cwd = cwd
        self.proc = None

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        if self.running:
            return False
        env = dict(os.environ)
        env['PYTHONUNBUFFERED'] = '1'
        self.proc = subprocess.Popen(
            self.argv, cwd=self.cwd, env=env, start_new_session=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        threading.Thread(target=self._pump, daemon=True).start()
        return True

    def _pump(self):
        p = self.proc
        if p is None or p.stdout is None:
            return
        path = os.path.join(LOG_DIR, f'{self.name}.log')
        try:
            fh = open(path, 'a')
        except Exception:
            fh = None
        for line in p.stdout:
            line = line.rstrip()
            if not line:
                continue
            if fh is not None:
                try:
                    fh.write(f'{datetime.now().strftime("%H:%M:%S")} {line}\n')
                    fh.flush()
                except Exception:
                    pass
            if self.name == 'ai' and ('[AI MODEL LOADED]' in line or 'Action:' in line):
                HUB.publish('ai_status', {'t': datetime.now().strftime('%H:%M:%S'),
                                          'msg': line[-220:]})
            if any(k in line for k in ('ERROR', 'Error', 'error', '[SAFETY', 'Traceback', 'WARN')):
                log(line, level='warn' if 'SAFETY' in line or 'WARN' in line else 'error',
                    src=self.name)
        if fh is not None:
            try:
                fh.close()
            except Exception:
                pass

    def stop(self, timeout=6.0):
        p = self.proc
        if p is None or p.poll() is not None:
            self.proc = None
            return False
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
        except Exception:
            try:
                p.terminate()
            except Exception:
                pass
        t0 = time.time()
        while time.time() - t0 < timeout:
            if p.poll() is not None:
                break
            time.sleep(0.1)
        if p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                pass
        self.proc = None
        return True


def kill_by_pattern(pattern):
    """Don tien trinh cu con sot lai (truoc khi dashboard khoi dong lai)."""
    try:
        subprocess.run(['pkill', '-f', pattern], timeout=5,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass


# --------------------------------------------------------------------------- log
_LOGS = deque(maxlen=400)
_LOG_ID = 0
_LOG_LOCK = threading.Lock()


def log(msg, level='info', src='sys'):
    global _LOG_ID
    ts = datetime.now().strftime('%H:%M:%S')
    with _LOG_LOCK:
        _LOG_ID += 1
        entry = {'id': _LOG_ID, 't': ts, 'lvl': level, 'src': src, 'msg': str(msg)[:400]}
        _LOGS.append(entry)
    HUB.publish('log', entry)
    if level in ('warn', 'error'):
        print(f'[{ts}] {level.upper():5s} {src}: {msg}', flush=True)


_csv_path = None


def csv_log(row):
    global _csv_path
    if _csv_path is None:
        return
    try:
        with open(_csv_path, 'a') as f:
            f.write(','.join(str(x) for x in row) + '\n')
    except Exception:
        pass


# --------------------------------------------------------------------------- ROS bridge
class Bridge(Node):
    def __init__(self):
        super().__init__('robot_dashboard')

        self.lock = threading.Lock()
        self.scan = None
        self.scan_time = 0.0
        self.odom_time = 0.0
        self.last_spin_time = time.monotonic()
        self.scan_stamps = deque(maxlen=30)
        self.map = None
        self.map_seq = 0
        self.map_png = None
        self.map_png_seq = -1
        self.last_map_event = None
        self.odom = None
        self.odom_xy = (0.0, 0.0, 0.0)

        # trang thai dieu khien
        self.mode = 'idle'
        # Sau reboot/restart can nguoi van hanh xac nhan truoc khi xe chay.
        self.estop = True
        self.manual_v = 0.0
        self.manual_w = 0.0
        self.manual_time = 0.0
        self.last_cmd = (0.0, 0.0)
        self.input_source = 'none'
        self.input_keys = ''
        self.ai_enabled = False

        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, qos_map)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # odom -> base_link do base_controller lo; base_link -> laser_frame thi minh lo
        self.tf_static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'laser_frame'
        t.transform.translation.z = 0.12
        t.transform.rotation.w = 1.0
        self.tf_static.sendTransform(t)

        self.create_timer(1.0 / CMD_HZ, self._cmd_timer)
        self.create_timer(1.0 / TELE_HZ, self._tele_timer)
        self.create_timer(1.0 / MAP_HZ, self._map_timer)
        self.create_timer(0.2, self._sys_timer)
        self.last_autosave_seq = -1
        self.create_timer(10.0, self._autosave_timer)

        self._t0 = time.time()

    # ---------------- callbacks
    def _on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.time()
        self.scan_stamps.append(self.scan_time)

    def _on_map(self, msg):
        with self.lock:
            self.map = msg
            self.map_seq += 1

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        th = 2.0 * math.atan2(q.z, q.w)
        with self.lock:
            self.odom = msg
            self.odom_xy = (p.x, p.y, th)
            self.odom_time = time.time()

    def sensors_ready(self):
        now = time.time()
        return (now - self.scan_time < 1.0 and
                now - self.odom_time < 1.0 and
                PROCS['base'].running and PROCS['lidar'].running)

    # ---------------- timers
    def _cmd_timer(self):
        """20 Hz: phat /cmd_vel khi o che do tay, hoac 0 khi E-STOP."""
        now = time.time()
        v = w = 0.0
        if not self.estop and self.mode != 'ai' and self.sensors_ready():
            if now - self.manual_time < MANUAL_TIMEOUT:
                v, w = self.manual_v, self.manual_w
        if not self.sensors_ready():
            self.manual_time = 0.0
            self.manual_v = self.manual_w = 0.0
        if self.estop or self.mode == 'ai':
            # ai navigator tu phat /cmd_vel; chi can nhuong duong
            if self.estop:
                self.manual_v = self.manual_w = 0.0
                self.cmd_pub.publish(Twist())
                self.last_cmd = (0.0, 0.0)
                return
        if (v, w) != self.last_cmd:
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(w)
            self.cmd_pub.publish(m)
            self.last_cmd = (v, w)
        elif v != 0.0 or w != 0.0:
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(w)
            self.cmd_pub.publish(m)

    def rays24(self):
        """24 tia theo dung quy uoc cua amr_drl_env.py (k=0 sau, k=12 truoc)."""
        s = self.scan
        if s is None:
            return None
        n = len(s.ranges)
        if n == 0:
            return None
        arr = np.asarray(s.ranges, dtype=np.float32)
        out = []
        for k in range(24):
            ang = -math.pi + k * 2.0 * math.pi / 24.0
            idx = int(round((ang - s.angle_min) / s.angle_increment)) % n
            d = float(arr[idx])
            if not math.isfinite(d) or d <= 0.0 or d > s.range_max:
                d = MAX_LIDAR
            out.append(round(d, 3))
        return out

    def _tele_timer(self):
        self.last_spin_time = time.monotonic()
        with self.lock:
            x, y, th = self.odom_xy
            odom = self.odom
            scan = self.scan
            m = self.map

        v = w = 0.0
        if odom is not None:
            v = odom.twist.twist.linear.x
            w = odom.twist.twist.angular.z

        rays = self.rays24()
        front = None
        if rays and time.time() - self.scan_time < 1.0:
            front = min(rays[i] for i in FRONT_RAYS)

        # tan so scan thuc
        hz = 0.0
        if len(self.scan_stamps) >= 5:
            span = self.scan_stamps[-1] - self.scan_stamps[0]
            if span > 0:
                hz = (len(self.scan_stamps) - 1) / span

        payload = {
            'mode': self.mode,
            'estop': self.estop,
            'pose': {'x': round(x, 4), 'y': round(y, 4), 'th': round(th, 4)},
            'vel': {'v': round(v, 3), 'w': round(w, 3)},
            'rpm': {
                'l': round((v - w * WHEEL_SEPARATION / 2.0) / (2 * math.pi * WHEEL_RADIUS) * 60.0, 1),
                'r': round((v + w * WHEEL_SEPARATION / 2.0) / (2 * math.pi * WHEEL_RADIUS) * 60.0, 1),
            },
            'scan': {
                'ok': scan is not None and (time.time() - self.scan_time) < 1.0,
                'hz': round(hz, 1),
                'n': len(scan.ranges) if scan is not None else 0,
                'front': round(front, 3) if front is not None else None,
                'rays': rays,
            },
            'map': {
                'seq': self.map_seq,
                'w': m.info.width if m is not None else 0,
                'h': m.info.height if m is not None else 0,
                'res': m.info.resolution if m is not None else 0.05,
                'ox': m.info.origin.position.x if m is not None else 0.0,
                'oy': m.info.origin.position.y if m is not None else 0.0,
            },
            'procs': PROC_STATE,
            'odom_ok': time.time() - self.odom_time < 1.0,
            'uptime': int(time.time() - self._t0),
        }
        HUB.publish('tele', payload)

        if odom is not None:
            csv_log([
                datetime.now().isoformat(timespec='milliseconds'),
                round(x, 3), round(y, 3), round(th, 3),
                round(v, 3), round(w, 3),
                round(front, 3) if front is not None else '',
                self.mode,
                round(self.manual_v, 3) if time.time() - self.manual_time < MANUAL_TIMEOUT else 0.0,
                round(self.manual_w, 3) if time.time() - self.manual_time < MANUAL_TIMEOUT else 0.0,
                round(self.last_cmd[0], 3), round(self.last_cmd[1], 3),
                self.input_source if time.time() - self.manual_time < MANUAL_TIMEOUT else 'none',
                self.input_keys if time.time() - self.manual_time < MANUAL_TIMEOUT else '',
            ])

    def _map_timer(self):
        with self.lock:
            m = self.map
            seq = self.map_seq
        if m is None or seq == self.map_png_seq:
            return
        png, meta = render_map(m)
        if png is None:
            return
        self.map_png_seq = seq
        payload = {'seq': seq, 'png': png, **meta}
        self.last_map_event = payload
        HUB.publish('map', payload)

    def _autosave_timer(self):
        """Tu dong luu ban do dinh ky moi 10s neu co du lieu moi."""
        with self.lock:
            m = self.map
            seq = self.map_seq
        if m is None or seq == self.last_autosave_seq:
            return
        if hasattr(m, 'data') and len(m.data) > 0:
            ok, _ = save_map(self, 'autosave_latest', silent=True)
            if ok:
                self.last_autosave_seq = seq

    def _sys_timer(self):
        HUB.publish('sys', sys_info())


def render_map(grid):
    """OccupancyGrid -> PNG base64 (nen toi, tuong xanh cyan)."""
    try:
        w, h = grid.info.width, grid.info.height
        data = np.asarray(grid.data, dtype=np.int16).reshape(h, w)
        img = np.zeros((h, w, 3), dtype=np.uint8)
        unknown = data < 0
        occ = data >= 50
        free = ~unknown & ~occ
        img[unknown] = (13, 17, 23)
        img[free] = (32, 38, 46)
        img[occ] = (86, 196, 255)
        # OccupancyGrid row 0 = y nho nhat -> lat doc de khop he toa do man hinh
        img = np.flipud(img)
        pil = Image.fromarray(img, 'RGB')
        buf = io.BytesIO()
        pil.save(buf, format='PNG', optimize=False, compress_level=1)
        b64 = base64.b64encode(buf.getvalue()).decode('ascii')
        known = int(np.count_nonzero(~unknown))
        return b64, {
            'w': w, 'h': h,
            'res': round(grid.info.resolution, 4),
            'ox': round(grid.info.origin.position.x, 4),
            'oy': round(grid.info.origin.position.y, 4),
            'known': round(known / float(w * h), 3) if w * h else 0.0,
            'occ': int(np.count_nonzero(occ)),
        }
    except Exception as exc:  # pragma: no cover
        log(f'Ve map loi: {exc}', level='error', src='map')
        return None, {}


def sys_info():
    import psutil
    out = {}
    try:
        with open('/sys/class/thermal/thermal_zone0/temp') as f:
            out['temp'] = round(int(f.read().strip()) / 1000.0, 1)
    except Exception:
        out['temp'] = None
    try:
        out['cpu'] = round(psutil.cpu_percent(interval=None), 1)
        out['ram'] = round(psutil.virtual_memory().percent, 1)
        d = psutil.disk_usage('/')
        out['disk_free'] = round(d.free / 1e9, 1)
    except Exception:
        pass
    try:
        with open('/proc/net/wireless') as f:
            lines = [l for l in f if ':' in l and 'wl' in l]
        if lines:
            parts = lines[0].split()
            out['rssi'] = int(float(parts[3].rstrip('.')))
            out['link'] = int(float(parts[2].rstrip('.')))
    except Exception:
        pass
    try:
        out['load'] = round(os.getloadavg()[0], 2)
    except Exception:
        pass
    return out


# --------------------------------------------------------------------------- processes
PROCS = {}
PROC_STATE = {'base': False, 'lidar': False, 'slam': False, 'ai': False}


def refresh_proc_state():
    PROC_STATE['slam'] = PROCS['slam'].running
    PROC_STATE['ai'] = PROCS['ai'].running
    PROC_STATE['base'] = PROCS['base'].running
    PROC_STATE['lidar'] = PROCS['lidar'].running


SUPERVISE = True
_restarts = {'base': 0, 'lidar': 0}


def _watch_procs():
    """Giam sat base_controller + LiDAR: chet thi tu khoi dong lai (toi da 5 lan)."""
    global SUPERVISE
    while True:
        if SUPERVISE:
            if BRIDGE is not None and time.monotonic() - BRIDGE.last_spin_time > 2.0:
                log('ROS executor dung xu ly callback - dung dashboard de watchdog firmware phanh',
                    level='error', src='safety')
                faulthandler.dump_traceback(file=sys.stderr, all_threads=True)
                os._exit(1)
            if BRIDGE is not None and BRIDGE.mode == 'ai' and not BRIDGE.sensors_ready():
                BRIDGE.estop = True
                BRIDGE.mode = 'idle'
                BRIDGE.manual_v = BRIDGE.manual_w = 0.0
                if PROCS['ai'].running:
                    PROCS['ai'].stop()
                log('E-STOP: mat scan/odom tuoi khi AI dang chay', level='error', src='safety')
                HUB.publish('estop', {'on': True})
            for k in ('base', 'lidar'):
                if not PROCS[k].running and _restarts[k] < 5:
                    _restarts[k] += 1
                    if PROCS[k].start():
                        log(f'{k} da tat - tu khoi dong lai (lan {_restarts[k]}/5)',
                            level='warn', src='proc')
                    else:
                        log(f'KHONG khoi dong lai duoc {k}', level='error', src='proc')
        refresh_proc_state()
        time.sleep(1.0)


def set_mode(bridge, mode):
    """idle | slam | ai.  Tra ve (ok, message)."""
    if mode not in ('idle', 'slam', 'ai'):
        return False, f'che do khong hop le: {mode}'
    if bridge.estop and mode != 'idle':
        return False, 'E-STOP dang bat - reset truoc'
    if mode == 'ai' and (time.monotonic() - bridge.last_spin_time > 1.0 or
                         not bridge.sensors_ready()):
        return False, 'LiDAR/odom khong cap nhat - khong cho AI chay'

    if mode != 'ai' and PROCS['ai'].running:
        PROCS['ai'].stop()
        log('Da tat AI navigator', src='mode')

    if mode == 'slam':
        if not PROCS['slam'].start():
            if not PROCS['slam'].running:
                return False, 'khong khoi dong duoc slam_toolbox'
        log('Che do SLAM: bat slam_toolbox, dieu khien tay', src='mode')

    elif mode == 'ai':
        if PROCS['ai'].running:
            log('AI navigator dang chay roi', src='mode')
        else:
            ok = PROCS['ai'].start()
            if not ok:
                return False, 'khong khoi dong duoc AI navigator'
            log('Che do AI: policy ONNX dang lai xe', src='mode')

    else:  # idle
        if PROCS['slam'].running:
            if bridge.map is not None:
                save_map(bridge, f"autosave_slam_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
            PROCS['slam'].stop()
            log('Da tat slam_toolbox', src='mode')
        log('Che do IDLE: chi con base + lidar', src='mode')

    bridge.mode = mode
    bridge.manual_v = bridge.manual_w = 0.0
    bridge.manual_time = 0.0
    HUB.publish('mode', {'mode': mode})
    refresh_proc_state()
    return True, f'mode={mode}'


def save_map(bridge, name, silent=False):
    with bridge.lock:
        m = bridge.map
    if m is None:
        return False, 'chua co ban do (chua quet)'
    name = ''.join(c for c in name if c.isalnum() or c in '-_') or 'map'
    w, h = m.info.width, m.info.height
    if w == 0 or h == 0 or not m.data:
        return False, 'ban do rong'
    data = np.asarray(m.data, dtype=np.int16).reshape(h, w)
    pgm = np.full((h, w), 205, dtype=np.uint8)      # unknown = 205
    pgm[data >= 50] = 0                              # occupied = 0
    pgm[(data >= 0) & (data < 50)] = 254             # free = 254
    pgm = np.flipud(pgm)                             # map_server: row 0 = y max

    base = os.path.join(MAP_DIR, name)
    tmp_pgm = base + '.pgm.tmp'
    tmp_yaml = base + '.yaml.tmp'
    try:
        with open(tmp_pgm, 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode('ascii'))
            f.write(pgm.tobytes())
            f.flush()
            os.fsync(f.fileno())
        with open(tmp_yaml, 'w') as f:
            f.write(f'image: {name}.pgm\n')
            f.write(f'resolution: {m.info.resolution}\n')
            f.write(f'origin: [{m.info.origin.position.x}, {m.info.origin.position.y}, 0.0]\n')
            f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_pgm, base + '.pgm')
        os.replace(tmp_yaml, base + '.yaml')
    except Exception as exc:
        for p in (tmp_pgm, tmp_yaml):
            if os.path.exists(p):
                try:
                    os.remove(p)
                except Exception:
                    pass
        return False, f'loi ghi file: {exc}'

    if not silent:
        log(f'Da luu map: {base}.pgm ({w}x{h})', src='map')
    return True, name


# --------------------------------------------------------------------------- flask
@app.route('/')
def index():
    return send_from_directory(STATIC_DIR, 'index.html')


@app.route('/api/health')
def health():
    return jsonify({
        'ok': True, 'mode': BRIDGE.mode, 'estop': BRIDGE.estop,
        'clients': HUB.count(), 'procs': PROC_STATE,
        'scan': time.time() - BRIDGE.scan_time < 1.0,
        'odom': time.time() - BRIDGE.odom_time < 1.0,
        'executor': time.monotonic() - BRIDGE.last_spin_time < 1.0,
        'map': BRIDGE.map is not None,
    })


@app.route('/api/mode', methods=['POST'])
def api_mode():
    body = request.get_json(force=True, silent=True) or {}
    ok, msg = set_mode(BRIDGE, body.get('mode', 'idle'))
    return jsonify({'ok': ok, 'msg': msg}), (200 if ok else 400)


@app.route('/api/cmd', methods=['POST'])
def api_cmd():
    """Lenh dieu khien tay: {v: m/s, w: rad/s}."""
    if BRIDGE.estop:
        return jsonify({'ok': False, 'msg': 'E-STOP dang bat'}), 409
    if BRIDGE.mode == 'ai':
        return jsonify({'ok': False, 'msg': 'AI dang lai, khong nhan lenh tay'}), 409
    if time.monotonic() - BRIDGE.last_spin_time > 1.0 or not BRIDGE.sensors_ready():
        return jsonify({'ok': False, 'msg': 'LiDAR/odom khong cap nhat - da khoa lai tay'}), 503
    body = request.get_json(force=True, silent=True) or {}
    try:
        v = float(body.get('v', 0.0))
        w = float(body.get('w', 0.0))
    except (TypeError, ValueError):
        return jsonify({'ok': False, 'msg': 'tham so khong hop le'}), 400
    if not math.isfinite(v) or not math.isfinite(w):
        return jsonify({'ok': False, 'msg': 'toc do phai la so huu han'}), 400
    if body.get('protocol') != MANUAL_PROTOCOL:
        return jsonify({'ok': False, 'msg': 'Trang dieu khien cu - nhan Ctrl+F5 de tai lai'}), 409
    v = max(-0.25, min(0.25, v))
    w = max(-1.2, min(1.2, w))
    BRIDGE.manual_v = v
    BRIDGE.manual_w = w
    BRIDGE.manual_time = time.time()
    # Diagnostic only: log which controls produced the requested twist. The
    # browser's key list is untrusted metadata, never used to drive the robot.
    BRIDGE.input_source = str(body.get('source', 'unknown'))[:16].replace(',', '')
    BRIDGE.input_keys = str(body.get('keys', ''))[:40].replace(',', '')
    return jsonify({'ok': True, 'v': v, 'w': w})


@app.route('/api/estop', methods=['POST'])
def api_estop():
    body = request.get_json(force=True, silent=True) or {}
    on = bool(body.get('on', True))
    BRIDGE.estop = on
    BRIDGE.manual_v = BRIDGE.manual_w = 0.0
    if on:
        if BRIDGE.map is not None:
            save_map(BRIDGE, 'autosave_latest', silent=True)
        if PROCS['ai'].running:
            PROCS['ai'].stop()
            log('E-STOP: da tat AI navigator', level='error', src='estop')
        BRIDGE.mode = 'idle'
        log('E-STOP BAT - da cat chuyen dong', level='error', src='estop')
    else:
        log('E-STOP da giai phong', level='warn', src='estop')
    HUB.publish('estop', {'on': on})
    return jsonify({'ok': True, 'estop': on})


@app.route('/api/map/save', methods=['POST'])
def api_map_save():
    body = request.get_json(force=True, silent=True) or {}
    name = body.get('name') or datetime.now().strftime('map_%Y%m%d_%H%M%S')
    ok, msg = save_map(BRIDGE, name)
    return jsonify({'ok': ok, 'msg': msg}), (200 if ok else 400)


@app.route('/api/map/reset', methods=['POST'])
def api_map_reset():
    """Xoa ban do hien tai va khoi dong lai slam_toolbox de quet tu dau."""
    try:
        if PROCS['slam'].running:
            PROCS['slam'].stop()
            time.sleep(1.5)
        if not PROCS['slam'].start():
            return jsonify({'ok': False, 'msg': 'khong khoi dong lai duoc slam_toolbox'}), 500
    except Exception as exc:
        return jsonify({'ok': False, 'msg': str(exc)}), 500

    with BRIDGE.lock:
        BRIDGE.map = None
        BRIDGE.map_seq = 0
    BRIDGE.map_png_seq = -1
    BRIDGE.last_map_event = None
    HUB.publish('mapclear', {})
    log('Da xoa ban do, quet lai tu dau', level='warn', src='map')
    return jsonify({'ok': True, 'msg': 'da xoa map'})


@app.route('/api/maps')
def api_maps():
    out = []
    for fn in sorted(os.listdir(MAP_DIR)):
        if fn.endswith('.yaml'):
            p = os.path.join(MAP_DIR, fn)
            out.append({'name': fn[:-5], 'size': os.path.getsize(p),
                        'mtime': datetime.fromtimestamp(os.path.getmtime(p)).strftime('%d/%m %H:%M')})
    return jsonify(out)


@app.route('/maps/<path:fn>')
def maps_file(fn):
    return send_from_directory(MAP_DIR, fn)


@app.route('/api/log.csv')
def api_log_csv():
    if _csv_path and os.path.exists(_csv_path):
        return send_from_directory(LOG_DIR, os.path.basename(_csv_path), as_attachment=True)
    return jsonify({'ok': False, 'msg': 'chua co log'}), 404


@app.route('/api/log/recent')
def api_log_recent():
    return jsonify(list(_LOGS)[-120:])


@app.route('/stream')
def stream():
    def gen():
        q = HUB.register()
        try:
            yield 'retry: 1500\n\n'
            yield 'event: snapshot\ndata: ' + json.dumps(snapshot()) + '\n\n'
            # client moi vao giua chung: gui ngay ban do da co (neu co)
            last_map = getattr(BRIDGE, 'last_map_event', None)
            if last_map:
                yield 'event: map\ndata: ' + json.dumps(last_map) + '\n\n'
            while True:
                try:
                    ev, data = q.get(timeout=15)
                except queue.Empty:
                    yield ': keep-alive\n\n'
                    continue
                yield f'event: {ev}\ndata: {json.dumps(data)}\n\n'
        except GeneratorExit:
            pass
        finally:
            HUB.unregister(q)

    return Response(gen(), mimetype='text/event-stream', headers={
        'Cache-Control': 'no-cache',
        'X-Accel-Buffering': 'no',
        'Connection': 'keep-alive',
    })


def snapshot():
    return {
        'mode': BRIDGE.mode, 'estop': BRIDGE.estop, 'procs': PROC_STATE,
        'map': {'seq': BRIDGE.map_png_seq},
        'logs': list(_LOGS)[-60:],
        'maps': [],
    }


# --------------------------------------------------------------------------- main
BRIDGE = None


def main():
    global BRIDGE, _csv_path

    log('=== AMR Dashboard khoi dong ===', src='sys')

    # don tien trinh cu de khong tranh cong serial
    for pat in ('sllidar_node', 'base_controller', 'ai_navigator', 'slam_toolbox',
                'robot_slam.launch', 'teleop_twist', 'static_transform_publisher'):
        kill_by_pattern(pat)
    time.sleep(2)

    rclpy.init()
    BRIDGE = Bridge()
    faulthandler.enable()

    PROCS['base'] = Proc('base', [
        'ros2', 'run', 'robot_base_controller', 'base_controller', '--ros-args',
        '-p', 'serial_port:=/dev/ttyACM0',
        '-p', f'wheel_radius:={WHEEL_RADIUS}',
        '-p', f'wheel_separation:={WHEEL_SEPARATION}',
        '-p', 'left_encoder_sign:=1.0', '-p', 'right_encoder_sign:=-1.0',
    ])
    PROCS['lidar'] = Proc('lidar', [
        'ros2', 'run', 'sllidar_ros2', 'sllidar_node', '--ros-args',
        '-p', 'serial_port:=/dev/ttyUSB0',
        '-p', 'serial_baudrate:=115200',
        '-p', 'frame_id:=laser_frame',
        '-p', 'angle_compensate:=true',
    ])
    PROCS['slam'] = Proc('slam', [
        'ros2', 'run', 'slam_toolbox', 'async_slam_toolbox_node', '--ros-args',
        '--params-file', SLAM_CONFIG,
    ])
    PROCS['ai'] = Proc('ai', [
        'python3', NAV_SCRIPT, '--ros-args',
        '-p', f'onnx_model_path:={ONNX_MODEL}',
        '-p', f'max_lidar_dist:={MAX_LIDAR}',
        '-p', 'min_safety_dist:=0.35',
        '-p', 'slow_dist:=0.75',
    ], cwd=os.path.expanduser('~'))

    for k in ('base', 'lidar'):
        if PROCS[k].start():
            log(f'Da khoi dong {k}', src='proc')
        else:
            log(f'KHONG khoi dong duoc {k}', level='error', src='proc')

    _csv_path = os.path.join(LOG_DIR, datetime.now().strftime('run_%Y%m%d_%H%M%S.csv'))
    with open(_csv_path, 'w') as f:
        f.write('time,x,y,theta,v,w,front,mode,manual_v,manual_w,cmd_v,cmd_w,input_source,input_keys\n')

    threading.Thread(target=_watch_procs, daemon=True).start()
    threading.Thread(target=lambda: rclpy.spin(BRIDGE), daemon=True).start()

    def _shutdown(*_):
        global SUPERVISE
        SUPERVISE = False
        log('Dang tat he thong...', level='warn', src='sys')
        for k in ('ai', 'slam', 'base', 'lidar'):
            try:
                PROCS[k].stop(timeout=3)
            except Exception:
                pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        os._exit(0)

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    time.sleep(3)
    log('San sang tai http://<ip-pi>:8080', src='sys')
    app.run(host='0.0.0.0', port=8080, threaded=True, debug=False, use_reloader=False)


if __name__ == '__main__':
    main()
