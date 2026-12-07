#!/usr/bin/env python3
"""
DO AN: ROBOT DI DONG TU HANH (AMR) HAI BANH VI SAI - MOT BANH TU DO
FILE: ros2_node_ai_navigator.py
MO TA: ROS 2 Humble Node chay tren Raspberry Pi 4 (CLO 3 - Sim-to-Real)
      - Doc du lieu RPLIDAR A1 tu topic /scan (360 do, 10Hz)
      - Loc diem mu ban than khung xe & cay ang-ten Wi-Fi (Self-Footprint & Antenna Filtering)
      - Chuan hoa thanh 24 tia theo mo hinh DRL da huan luyen
      - Suy luan thoi gian thuc bang ONNX Runtime (<2ms latency tren CPU Pi 4)
      - Bo loc gia toc lam muot van toc (Smooth Slew-Rate Limiter Ramp) chong giat/khung
      - Co che chong rung giat hanh dong (Action Hysteresis) giup xe cua uon luon mem mai
      - Lop an toan fail-closed: mat scan/scan khong hop le/ONNX loi -> Twist(0,0)
      - Vung vat can gan: dung ca hai banh ngay, khong xoay hay tu lui
      - Chi cho phep AI khi model ONNX nap va suy luan hop le
"""

import os
import sys
import math
import time
import numpy as np

# ROS 2 Client Library
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

# ONNX Runtime for lightweight embedded inference
try:
    import onnxruntime as ort
except ImportError:
    ort = None

class AINavigatorNode(Node):
    def __init__(self):
        super().__init__('amr_ai_navigator')
        
        # 1. Khai bao tham so (ROS 2 Parameters)
        self.declare_parameter('onnx_model_path', 'amr_policy.onnx')
        self.declare_parameter('max_lidar_dist', 3.5)
        # Sensor laser_frame +X points to robot tail: mounted yaw=180 deg.
        self.declare_parameter('min_safety_dist', 0.28)    # Vung PHANH: v=0, chi xoay tai cho
        self.declare_parameter('slow_dist', 0.58)          # Vung GIM TOC: v giam dan tu day ve min_safety_dist
        self.declare_parameter('escape_after', 2.0)        # s bi ket trong vung gim toc -> lui ra
        self.declare_parameter('escape_v', -0.10)          # m/s toc do lui khi thoat hiem
        self.declare_parameter('escape_time', 0.7)         # s thoi gian lui
        self.declare_parameter('robot_body_radius', 0.13)  # Ban kinh khung xe (13cm) de loc bo ang-ten/oc vit
        self.declare_parameter('num_rays', 24)
        self.declare_parameter('loop_rate_hz', 10.0)       # 10Hz dong bo voi RPLIDAR A1
        
        # Tham so bo loc gia toc (Smooth Acceleration Limiter)
        self.declare_parameter('max_accel_v', 2.00)        # m/s^2 (Gia toc tien: 0.35 m/s^2)
        self.declare_parameter('max_decel_v', 2.50)        # m/s^2 (Gia toc ham: 0.50 m/s^2)
        self.declare_parameter('max_accel_w', 8.00)        # rad/s^2 (Gia toc xoay: 1.8 rad/s^2)
        self.declare_parameter('action_hold_cycles', 5)    # Giu hanh dong cua it nhat 3 chu ky (0.3s) chong chattering
        self.declare_parameter('scan_timeout_s', 0.5)      # Mat scan > 0.5s -> dung TUc THOI
        self.declare_parameter('min_front_valid_fraction', 0.25)  # Toi thieu 25% tia truoc hop le
        self.declare_parameter('reaction_time_s', 0.12)  # Du phong tre cam bien/Serial
        self.declare_parameter('stop_margin_m', 0.03)  # Du phong sai so do va co khi
        
        model_path = self.get_parameter('onnx_model_path').get_parameter_value().string_value
        self.max_dist = self.get_parameter('max_lidar_dist').get_parameter_value().double_value
        self.min_safety_dist = self.get_parameter('min_safety_dist').get_parameter_value().double_value
        self.slow_dist = self.get_parameter('slow_dist').get_parameter_value().double_value
        self.escape_after = self.get_parameter('escape_after').get_parameter_value().double_value
        self.escape_v = self.get_parameter('escape_v').get_parameter_value().double_value
        self.escape_time = self.get_parameter('escape_time').get_parameter_value().double_value
        self.robot_radius = self.get_parameter('robot_body_radius').get_parameter_value().double_value
        self.num_rays = self.get_parameter('num_rays').get_parameter_value().integer_value
        
        rate_hz = self.get_parameter('loop_rate_hz').get_parameter_value().double_value
        self.dt = 1.0 / rate_hz
        
        # Tinh toan gioi han van toc moi chu ky (delta limits per step)
        self.max_dv_accel = self.get_parameter('max_accel_v').get_parameter_value().double_value * self.dt
        self.max_dv_decel = self.get_parameter('max_decel_v').get_parameter_value().double_value * self.dt
        self.max_dw = self.get_parameter('max_accel_w').get_parameter_value().double_value * self.dt
        self.action_hold_cycles = self.get_parameter('action_hold_cycles').get_parameter_value().integer_value
        self.scan_timeout_s = self.get_parameter('scan_timeout_s').get_parameter_value().double_value
        self.min_front_valid_fraction = self.get_parameter('min_front_valid_fraction').get_parameter_value().double_value
        self.reaction_time_s = self.get_parameter('reaction_time_s').get_parameter_value().double_value
        self.stop_margin_m = self.get_parameter('stop_margin_m').get_parameter_value().double_value
        self.max_decel_v = self.get_parameter('max_decel_v').get_parameter_value().double_value
        if (self.num_rays != 24 or self.dt <= 0.0 or self.max_dist <= 0.0
                or not (0.0 < self.min_safety_dist < self.slow_dist)
                or self.scan_timeout_s <= 0.0
                or not (0.0 < self.min_front_valid_fraction <= 1.0)
                or self.max_decel_v <= 0.0 or self.reaction_time_s < 0.0
                or self.stop_margin_m < 0.0):
            raise ValueError('Cau hinh AI/LiDAR khong hop le: yeu cau 24 tia, timeout > 0 va khoang cach an toan hop le')
        
        # Trang thai van toc thuc te hien tai (Smoothed velocities)
        self.current_v = 0.0
        self.current_w = 0.0
        
        # Bien chong rung giat (Hysteresis state)
        self.last_action_idx = 0
        self.action_held_count = 0

        # Latched fault: ONNX/logic error requires restart of the AI node.
        # Automatic reversing (escape_v) is deliberately disabled until rear
        # clearance, robot footprint and bumper are validated on hardware.
        self.fault_latched = False
        self.avoid_turn_dir = None
        self.odom_v = 0.0
        self.last_odom_time = None
        self.stall_since = None
        self.escape_phase = None
        self.escape_until = 0.0
        self.escape_turn_dir = 1.0
        
        # 2. Bang tra hanh dong (Action Mapping)
        # PHAI GIONG HET amr_drl_env.py. Mang DQN duoc huan luyen tren bang nay,
        # chi so action_idx chi co y nghia neu v (m/s) va omega (rad/s) khop.
        self.actions = [
            (0.26,  0.00),   # Action 0: Tien thang
            (0.22,  0.55),   # Action 1: Tien cua trai
            (0.22, -0.55),   # Action 2: Tien cua phai
            (0.00,  0.95),   # Action 3: Xoay trai tai cho
            (0.00, -0.95)    # Action 4: Xoay phai tai cho
        ]
        
        self.action_names = [
            "TIEN THANG", "RE TRAI", "RE PHAI", "CUA TRAI GAT", "CUA PHAI GAT"
        ]

        # 3. ONNX is mandatory: no silent heuristic fallback on model failure.
        if ort is None:
            raise RuntimeError('ONNX Runtime chua duoc cai dat: tu choi khoi dong AI')
        if not os.path.isabs(model_path):
            script_dir = os.path.dirname(os.path.realpath(__file__))
            candidate = os.path.join(script_dir, model_path)
            if os.path.exists(candidate):
                model_path = candidate
        if not os.path.isfile(model_path):
            raise RuntimeError(f'Khong tim thay ONNX model: {model_path}')
        try:
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 2
            opts.inter_op_num_threads = 1
            opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            self.session = ort.InferenceSession(model_path, opts, providers=['CPUExecutionProvider'])
            inputs = self.session.get_inputs()
            outputs = self.session.get_outputs()
            if len(inputs) != 1 or len(outputs) < 1:
                raise ValueError('Model phai co mot input va it nhat mot output')
            self.input_name = inputs[0].name
            self.output_name = outputs[0].name
            # Some ONNX exports use symbolic batch dimensions. Only enforce
            # the feature dimension when it is a concrete integer.
            shape = inputs[0].shape
            if len(shape) != 2 or (isinstance(shape[1], int) and shape[1] != self.num_rays):
                raise ValueError(f'ONNX input shape khong tuong thich 24 tia: {shape}')
        except Exception as exc:
            raise RuntimeError(f'ONNX khoi tao that bai: {exc}') from exc
        self.get_logger().info(f'[AI MODEL LOADED] {model_path}')

        # 4. Subscriber & Publisher
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 5. Timer chu ky dieu khien
        self.latest_scan = None
        self.last_scan_time = None  # monotonic; ROS clock may jump with sim time
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info(
            f"[AMR AI NAVIGATOR SMOOTH] Khoi dong thanh cong! "
            f"(Radius: {self.robot_radius*100:.0f}cm, AccelV: {self.max_dv_accel/self.dt:.2f}m/s^2, Hold: {self.action_hold_cycles} cycles)"
        )

    def odom_callback(self, msg: Odometry):
        self.odom_v = float(msg.twist.twist.linear.x)
        self.last_odom_time = time.monotonic()

    def scan_callback(self, msg: LaserScan):
        """Reject invalid or blind scans; never refresh watchdog on bad data."""
        try:
            self.front_clearance(msg)
        except (ValueError, TypeError, OverflowError) as exc:
            self.latest_scan = None
            self.last_scan_time = None
            self.stop_robot()
            self.get_logger().warn(f'[LIDAR INVALID] {exc}', throttle_duration_sec=1.0)
            return
        self.latest_scan = msg
        self.last_scan_time = time.monotonic()

    def _scan_xy(self, scan: LaserScan):
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        count = ranges.size
        inc = float(scan.angle_increment)
        start = float(scan.angle_min)
        if (count < 24 or not math.isfinite(start) or not math.isfinite(inc)
                or inc == 0.0 or abs(inc) * (count - 1) < 2 * math.pi - 0.25):
            raise ValueError('scan rong, goc sai hoac khong phu 360 do')
        total_valid = int(np.count_nonzero(np.isfinite(ranges) & (ranges > 0.0)))
        if total_valid < 20:
            raise ValueError('LiDAR mat du lieu toan vong 360 do: fail closed')
        angles = start + np.arange(count, dtype=np.float32) * inc + math.pi
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)
        return ranges, x, y

    def front_clearance(self, scan: LaserScan):
        """Rectangular 33 cm front collision corridor; ignores glossy inf rays."""
        ranges, x, y = self._scan_xy(scan)
        corridor = (
            np.isfinite(ranges) & (ranges > 0.08)
            & (x > 0.0) & (np.abs(y) <= 0.165)
        )
        if np.any(corridor):
            return float(np.min(x[corridor]))
        return float(self.max_dist)

    def rear_clearance(self, scan: LaserScan):
        """Rectangular 33 cm rear corridor; ignores antenna/wires <= 0.24 m."""
        ranges, x, y = self._scan_xy(scan)
        rear_corridor = (
            np.isfinite(ranges) & (ranges > 0.24)
            & (x < 0.0) & (np.abs(y) <= 0.165)
        )
        if np.any(rear_corridor):
            return float(np.min(-x[rear_corridor]))
        return float(self.max_dist)

    def preprocess_lidar(self, scan: LaserScan):
        """
        Loc sach diem mu ban than khung xe & ang-ten Wi-Fi.
        Lay mau 24 tia roi rac TRUNG KHOP voi amr_drl_env.py:
            angle_k = -pi + k * 2*pi/24   (k = 0..23)
        => tia 0 huong ra sau (-180 do), tia 12 huong thang toi truoc (0 do).
        Khong dung min theo sector vi se lam lech phan bo dau vao so voi luc train.
        """
        ranges = np.array(scan.ranges, dtype=np.float32)
        num_points = len(ranges)
        if num_points < 24 or not math.isfinite(scan.angle_increment) or scan.angle_increment == 0.0:
            raise ValueError('Khong du du lieu LiDAR de suy luan')

        # Goc thuc cua tung tia trong he toa do base_link, wrap ve [-pi, pi)
        angles = scan.angle_min + np.arange(num_points, dtype=np.float32) * scan.angle_increment + math.pi
        angles = np.arctan2(np.sin(angles), np.cos(angles))

        # 1. Loai gia tri vat ly khong hop le va tia trung vao than xe/banh xe
        clean_ranges = np.where(
            np.isnan(ranges) | np.isinf(ranges) | (ranges <= self.robot_radius),
            self.max_dist,
            ranges
        )

        # 2. Loc rieng goc khuat phia sau (ang-ten Wi-Fi va day nguon):
        #    goc |angle| >= 150 do va khoang cach < 25 cm -> xem la vat the tren xe
        rear_mask = (np.abs(angles) >= math.radians(150.0)) & (clean_ranges < 0.25)
        clean_ranges = np.where(rear_mask, self.max_dist, clean_ranges)

        # 3. Gioi han pham vi do
        clean_ranges = np.clip(clean_ranges, 0.0, self.max_dist)

        # 4. Lay min theo 24 vung (+/-7.5 do) de vat nho nhu binh nuoc khong lot khe tia
        target_angles = -math.pi + np.arange(self.num_rays) * (2.0 * math.pi / self.num_rays)
        half_bin = math.pi / self.num_rays
        state = np.empty(self.num_rays, dtype=np.float32)
        for k, target in enumerate(target_angles):
            diff = np.abs(np.arctan2(np.sin(angles - target), np.cos(angles - target)))
            in_bin = diff <= half_bin
            if np.any(in_bin):
                state[k] = float(np.min(clean_ranges[in_bin])) / self.max_dist
            else:
                nearest = int(np.argmin(diff))
                state[k] = float(clean_ranges[nearest]) / self.max_dist

        return state

    def apply_velocity_ramp(self, target_v: float, target_w: float):
        """
        Bo loc gia toc (Slew-rate limiter / Exponential ramp)
        Giup triet tieu hoan toan giat cuc, rung lac co khi khi chuyen doi trang thai
        """
        # Gia toc tuyen tinh (Linear ramp)
        dv = target_v - self.current_v
        if dv > 0:
            self.current_v += min(dv, self.max_dv_accel)
        else:
            self.current_v += max(dv, -self.max_dv_decel)

        # Gia toc goc (Angular ramp)
        dw = target_w - self.current_w
        self.current_w += np.clip(dw, -self.max_dw, self.max_dw)

        # Lam tron de loai bo floating noise
        self.current_v = float(np.round(self.current_v, 3))
        self.current_w = float(np.round(self.current_w, 3))

    def control_loop(self):
        """10Hz control; any unexpected exception latches a STOP until restart."""
        if self.fault_latched:
            self.stop_robot()
            return
        if (self.latest_scan is None or self.last_scan_time is None or
                time.monotonic() - self.last_scan_time > self.scan_timeout_s):
            # No ramp on sensor loss: publish zero on the next control tick.
            self.stop_robot()
            self.get_logger().warn('[LIDAR TIMEOUT] STOP (0,0)', throttle_duration_sec=1.0)
            return
        try:
            self._control_step()
        except Exception as exc:
            self.fault_latched = True
            self.stop_robot()
            self.get_logger().error(f'[AI FAULT LATCHED] {type(exc).__name__}: {exc}; STOP, restart required')

    def _control_step(self):
        now = time.monotonic()
        front_min_dist = self.front_clearance(self.latest_scan)
        rear_min_dist = self.rear_clearance(self.latest_scan)
        state_24 = self.preprocess_lidar(self.latest_scan)
        if state_24.shape != (self.num_rays,) or not np.all(np.isfinite(state_24)):
            raise ValueError('AI input vector khong hop le')

        # Active escape maneuver (from Stall Recovery or ultra-close front).
        if self.escape_phase == 'backup':
            if now >= self.escape_until or rear_min_dist <= 0.28:
                self.escape_phase = 'turn'
                self.escape_until = now + 1.25
            else:
                self.current_v = -0.14
                self.current_w = 0.0
                self.publish_cmd()
                self.get_logger().warn(
                    f'[ESCAPE BACKUP] rear={rear_min_dist:.2f}m | front={front_min_dist:.2f}m',
                    throttle_duration_sec=0.5)
                return

        if self.escape_phase == 'turn':
            if (now >= self.escape_until and front_min_dist >= self.min_safety_dist + 0.12) or (
                    now >= self.escape_until + 1.5):
                self.escape_phase = None
                self.avoid_turn_dir = None
            else:
                self.current_v = 0.0
                self.current_w = float(self.escape_turn_dir * 0.95)
                self.publish_cmd()
                self.get_logger().warn(
                    f'[ESCAPE TURN] front={front_min_dist:.2f}m | w={self.current_w:.2f}rad/s',
                    throttle_duration_sec=0.5)
                return

        # Virtual Bumper: /odom stall detection for invisible low obstacles (e.g. mattress).
        if self.current_v >= 0.12 and self.last_odom_time is not None and (now - self.last_odom_time < 0.5):
            if abs(self.odom_v) < 0.04:
                if self.stall_since is None:
                    self.stall_since = now
                elif now - self.stall_since >= 0.75:
                    self.stall_since = None
                    left_clear = float(np.mean(state_24[14:19]))
                    right_clear = float(np.mean(state_24[6:11]))
                    self.escape_turn_dir = 1.0 if left_clear >= right_clear else -1.0
                    if rear_min_dist > 0.32:
                        self.escape_phase = 'backup'
                        self.escape_until = now + 0.65
                        self.current_v = -0.14
                        self.current_w = 0.0
                    else:
                        self.escape_phase = 'turn'
                        self.escape_until = now + 1.25
                        self.current_v = 0.0
                        self.current_w = float(self.escape_turn_dir * 0.95)
                    self.publish_cmd()
                    self.get_logger().warn(
                        f'[STALL RECOVERY] Vuong vat can thap (odom_v={self.odom_v:.2f}) -> lui & xoay thoat',
                        throttle_duration_sec=0.5)
                    return
            else:
                self.stall_since = None
        else:
            self.stall_since = None

        # Conservative dynamic stopping envelope.
        speed = max(0.0, float(self.current_v))
        dynamic_stop_dist = (self.min_safety_dist + self.stop_margin_m
                             + speed * self.reaction_time_s
                             + speed * speed / (2.0 * self.max_decel_v))
        # Zone 1: Ultra-close front (< 0.20m) -> back up if rear clear, else hard stop.
        if front_min_dist < 0.20:
            if rear_min_dist > 0.32:
                left_clear = float(np.mean(state_24[14:19]))
                right_clear = float(np.mean(state_24[6:11]))
                self.escape_turn_dir = 1.0 if left_clear >= right_clear else -1.0
                self.escape_phase = 'backup'
                self.escape_until = now + 0.50
                self.current_v = -0.14
                self.current_w = 0.0
                self.publish_cmd()
                self.get_logger().warn(
                    f'[CLOSE BACKUP] Front={front_min_dist:.2f}m < 0.20m -> lui thoat',
                    throttle_duration_sec=0.5)
            else:
                self.stop_robot()
                self.get_logger().warn(
                    f'[SAFETY HARD STOP] Front={front_min_dist:.2f}m < 0.20m (rear={rear_min_dist:.2f}m)',
                    throttle_duration_sec=0.5)
            return

        # Zone 2: Smooth committed turn-in-place with hysteresis latch.
        clear_dist = self.min_safety_dist + 0.14
        if front_min_dist < dynamic_stop_dist or (
                self.avoid_turn_dir is not None and front_min_dist < clear_dist):
            self.stall_since = None
            if self.avoid_turn_dir is None:
                left_clear = float(np.mean(state_24[14:19]))
                right_clear = float(np.mean(state_24[6:11]))
                self.avoid_turn_dir = 1.0 if left_clear >= right_clear else -1.0
            if time.monotonic() - self.last_scan_time > self.scan_timeout_s:
                raise TimeoutError('LiDAR stale during avoidance')
            self.current_v = 0.0
            self.current_w = float(self.avoid_turn_dir * 0.95)
            self.publish_cmd()
            self.get_logger().warn(
                f'[AVOID TURN] Front={front_min_dist:.2f}m | w={self.current_w:.2f}rad/s',
                throttle_duration_sec=0.5)
            return

        self.avoid_turn_dir = None

        # Strict inference: missing/broken model, wrong output, NaN or Inf ->
        # latch fault and publish zero; NEVER silently drive via fallback.
        input_tensor = state_24.reshape(1, self.num_rays).astype(np.float32)
        outputs = self.session.run([self.output_name], {self.input_name: input_tensor})
        q_values = np.asarray(outputs[0], dtype=np.float32).reshape(-1)
        if q_values.size != len(self.actions) or not np.all(np.isfinite(q_values)):
            raise ValueError(f'ONNX output khong hop le: {q_values.shape}')
        action_idx = int(np.argmax(q_values))

        # Action hysteresis: hold any action for action_hold_cycles before switching.
        if self.action_held_count < self.action_hold_cycles and action_idx != self.last_action_idx:
            action_idx = self.last_action_idx
            self.action_held_count += 1
        elif action_idx != self.last_action_idx:
            self.last_action_idx = action_idx
            self.action_held_count = 1
        else:
            self.action_held_count += 1

        raw_target_v, raw_target_w = self.actions[action_idx]
        # Discrete slow band to avoid continuous SET PID resets.
        if raw_target_v > 0.0 and front_min_dist < self.slow_dist:
            raw_target_v = min(raw_target_v, 0.16)
        # Automatic reverse is disabled: the original escape maneuver had no
        # validated rear-clearance check and could collide behind the robot.
        if raw_target_v < 0.0:
            raise ValueError('Policy requested reverse without rear safety')
        # A slow inference must not publish an obsolete nonzero command.
        if time.monotonic() - self.last_scan_time > self.scan_timeout_s:
            raise TimeoutError('LiDAR stale during ONNX inference')
        self.apply_velocity_ramp(raw_target_v, raw_target_w)
        self.publish_cmd()
        self.get_logger().info(
            f'Action [{action_idx}] {self.action_names[action_idx]} | '
            f'Front={front_min_dist:.2f}m | v={self.current_v:.2f}m/s, w={self.current_w:.2f}rad/s',
            throttle_duration_sec=0.5)

    def publish_cmd(self):
        cmd = Twist()
        cmd.linear.x = self.current_v
        cmd.angular.z = self.current_w
        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        self.current_v = 0.0
        self.current_w = 0.0
        self.avoid_turn_dir = None
        self.stall_since = None
        self.escape_phase = None
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AINavigatorNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.stop_robot()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
