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
      - Tang phan xa an toan dinh huong (Direction-Aware Emergency Safety Reflex)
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
        self.declare_parameter('min_safety_dist', 0.35)    # Vung PHANH: v=0, chi xoay tai cho
        self.declare_parameter('slow_dist', 0.75)          # Vung GIM TOC: v giam dan tu day ve min_safety_dist
        self.declare_parameter('escape_after', 2.0)        # s bi ket trong vung gim toc -> lui ra
        self.declare_parameter('escape_v', -0.10)          # m/s toc do lui khi thoat hiem
        self.declare_parameter('escape_time', 0.7)         # s thoi gian lui
        self.declare_parameter('robot_body_radius', 0.13)  # Ban kinh khung xe (13cm) de loc bo ang-ten/oc vit
        self.declare_parameter('num_rays', 24)
        self.declare_parameter('loop_rate_hz', 10.0)       # 10Hz dong bo voi RPLIDAR A1
        
        # Tham so bo loc gia toc (Smooth Acceleration Limiter)
        self.declare_parameter('max_accel_v', 0.35)        # m/s^2 (Gia toc tien: 0.35 m/s^2)
        self.declare_parameter('max_decel_v', 0.50)        # m/s^2 (Gia toc ham: 0.50 m/s^2)
        self.declare_parameter('max_accel_w', 1.80)        # rad/s^2 (Gia toc xoay: 1.8 rad/s^2)
        self.declare_parameter('action_hold_cycles', 3)    # Giu hanh dong cua it nhat 3 chu ky (0.3s) chong chattering
        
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
        
        # Trang thai van toc thuc te hien tai (Smoothed velocities)
        self.current_v = 0.0
        self.current_w = 0.0
        
        # Bien chong rung giat (Hysteresis state)
        self.last_action_idx = 0
        self.action_held_count = 0

        # Trang thai lop an toan (vung gim toc / thoat hiem)
        self.creep_since = None
        self.escape_until = None
        
        # 2. Bang tra hanh dong (Action Mapping)
        # PHAI GIONG HET amr_drl_env.py. Mang DQN duoc huan luyen tren bang nay,
        # chi so action_idx chi co y nghia neu v (m/s) va omega (rad/s) khop.
        self.actions = [
            (0.18,  0.00),   # Action 0: Tien thang
            (0.15,  0.50),   # Action 1: Tien cua trai
            (0.15, -0.50),   # Action 2: Tien cua phai
            (0.00,  0.80),   # Action 3: Xoay trai tai cho
            (0.00, -0.80)    # Action 4: Xoay phai tai cho
        ]
        
        self.action_names = [
            "TIEN THANG", "RE TRAI", "RE PHAI", "CUA TRAI GAT", "CUA PHAI GAT"
        ]

        # 3. Khoi tao ONNX Runtime Session
        if ort is None:
            self.get_logger().error("Chua cai dat onnxruntime! Chay: pip3 install onnxruntime")
            self.session = None
        else:
            if not os.path.isabs(model_path):
                script_dir = os.path.dirname(os.path.realpath(__file__))
                candidate = os.path.join(script_dir, model_path)
                if os.path.exists(candidate):
                    model_path = candidate
                    
            if os.path.exists(model_path):
                opts = ort.SessionOptions()
                opts.intra_op_num_threads = 2
                opts.inter_op_num_threads = 1
                opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
                opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                
                self.session = ort.InferenceSession(model_path, opts, providers=['CPUExecutionProvider'])
                self.input_name = self.session.get_inputs()[0].name
                self.output_name = self.session.get_outputs()[0].name
                self.get_logger().info(f"[AI MODEL LOADED] Thanh cong: {model_path}")
            else:
                self.get_logger().error(f"Khong tim thay file ONNX model tai: {model_path}")
                self.session = None

        # 4. Subscriber & Publisher
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 5. Timer chu ky dieu khien
        self.latest_scan = None
        self.last_scan_time = self.get_clock().now()
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info(
            f"[AMR AI NAVIGATOR SMOOTH] Khoi dong thanh cong! "
            f"(Radius: {self.robot_radius*100:.0f}cm, AccelV: {self.max_dv_accel/self.dt:.2f}m/s^2, Hold: {self.action_hold_cycles} cycles)"
        )

    def scan_callback(self, msg: LaserScan):
        """Luu giu lieu quet LiDAR moi nhat tu RPLIDAR A1"""
        self.latest_scan = msg
        self.last_scan_time = self.get_clock().now()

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
        if num_points == 0 or scan.angle_increment == 0.0:
            return np.ones(self.num_rays, dtype=np.float32)

        # Goc thuc cua tung tia trong he toa do base_link, wrap ve [-pi, pi)
        angles = scan.angle_min + np.arange(num_points, dtype=np.float32) * scan.angle_increment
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

        # 4. Lay mau 24 tia roi rac dung goc cua moi truong mo phong
        target_angles = -math.pi + np.arange(self.num_rays) * (2.0 * math.pi / self.num_rays)
        state = np.empty(self.num_rays, dtype=np.float32)
        for k, target in enumerate(target_angles):
            diff = np.arctan2(np.sin(angles - target), np.cos(angles - target))
            nearest = int(np.argmin(np.abs(diff)))
            state[k] = clean_ranges[nearest] / self.max_dist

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
        """Chu ky ra quyet dinh AI 10Hz"""
        # Watchdog: Neu mat tin hieu scan qua 0.5s -> Dung robot tu tu
        elapsed = (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9
        if elapsed > 0.5 or self.latest_scan is None:
            self.apply_velocity_ramp(0.0, 0.0)
            self.publish_cmd()
            return

        # 1. Tien xu ly du lieu LiDAR thanh vector 24 chieu (da loc ang-ten)
        state_24 = self.preprocess_lidar(self.latest_scan)

        # 2. Xac dinh khoang cach vat can phia truoc (Front Arc: -30 do den +30 do)
        # Voi quy uoc cua amr_drl_env.py: tia 12 = 0 do (thang truoc),
        # tia 10..14 = -30, -15, 0, +15, +30 do.
        front_rays = [10, 11, 12, 13, 14]
        front_min_dist = float(np.min(state_24[front_rays]) * self.max_dist)
        overall_min_dist = float(np.min(state_24) * self.max_dist)

        # 3. Tang phan xa an toan dinh huong (Direction-Aware Safety Reflex)
        # 3a. VUNG PHANH: vat can ngay truoc mat -> v=0, chi xoay tai cho.
        if front_min_dist < self.min_safety_dist:
            self.creep_since = None
            self.escape_until = None
            target_v = 0.0
            # Xoay sang huong co khoang trong rong hon
            left_clearance = np.mean(state_24[13:19])    # +15 .. +90 do
            right_clearance = np.mean(state_24[6:12])    # -90 .. -15 do
            target_w = 0.85 if left_clearance >= right_clearance else -0.85

            self.apply_velocity_ramp(target_v, target_w)
            self.publish_cmd()
            self.get_logger().warn(
                f"[SAFETY BRAKE] Vat can phia truoc qua gan ({front_min_dist:.2f}m < "
                f"{self.min_safety_dist:.2f}m)! v=0, chi xoay thoat.",
                throttle_duration_sec=0.5
            )
            return

        # 3b. VUNG GIM TOC: tu slow_dist ve min_safety_dist thi v giam tuyen tinh ve 0.
        # Day la lop chong lat xe: khong bao gio lao 0.15 m/s vao vat can con 0.32 m.
        if front_min_dist < self.slow_dist:
            if self.creep_since is None:
                self.creep_since = time.time()
            # Neu bi ket trong vung gim toc qua lau -> lui ra roi xoay
            if self.escape_until is not None and time.time() < self.escape_until:
                left_clearance = np.mean(state_24[13:19])
                right_clearance = np.mean(state_24[6:12])
                target_w = 0.7 if left_clearance >= right_clearance else -0.7
                self.apply_velocity_ramp(self.escape_v, target_w)
                self.publish_cmd()
                self.get_logger().warn(
                    f"[ESCAPE] Lui ra khoi vat can (front={front_min_dist:.2f}m).",
                    throttle_duration_sec=0.5
                )
                return
            if time.time() - self.creep_since > self.escape_after:
                self.escape_until = time.time() + self.escape_time
                self.creep_since = time.time()
        else:
            self.creep_since = None
            self.escape_until = None

        # He so giam toc: 0.0 tai min_safety_dist -> 1.0 tai slow_dist
        speed_scale = float(
            np.clip((front_min_dist - self.min_safety_dist) /
                    max(self.slow_dist - self.min_safety_dist, 1e-6), 0.0, 1.0)
        )

        # 4. Suy luan bang mang DRL thong qua ONNX Runtime
        if self.session is not None:
            input_tensor = state_24.reshape(1, self.num_rays).astype(np.float32)
            outputs = self.session.run([self.output_name], {self.input_name: input_tensor})
            q_values = outputs[0][0]
            action_idx = int(np.argmax(q_values))
        else:
            action_idx = 0 if front_min_dist > 0.6 else 3

        # 5. Co che chong rung giat hanh dong (Action Hysteresis)
        # Neu dang trong chu ky giu cua, tiep tuc giu huong re de bo cua muot ma
        if self.last_action_idx in [1, 2, 3, 4] and self.action_held_count < self.action_hold_cycles:
            if action_idx == 0 and front_min_dist < 0.65:
                # Neu phia truoc chua thuc su thong thoang, tiep tuc hoan tat goc re
                action_idx = self.last_action_idx
            self.action_held_count += 1
        else:
            if action_idx != self.last_action_idx:
                self.last_action_idx = action_idx
                self.action_held_count = 1

        raw_target_v, raw_target_w = self.actions[action_idx]

        # Giam toc do tien theo khoang cach con lai (chong lat xe khi sat vat can).
        # Chi ap dung cho chieu TIEN, khong dung toc do xoay.
        if raw_target_v > 0.0:
            raw_target_v *= speed_scale

        # 6. Chay qua bo loc gia toc (Smooth Velocity Ramp)
        self.apply_velocity_ramp(raw_target_v, raw_target_w)
        self.publish_cmd()

        self.get_logger().info(
            f"Action: [{action_idx}] {self.action_names[action_idx]:<12} | "
            f"FrontDist: {front_min_dist:4.2f}m | Smoothed: v={self.current_v:4.2f}m/s, w={self.current_w:4.2f}rad/s",
            throttle_duration_sec=0.5
        )

    def publish_cmd(self):
        cmd = Twist()
        cmd.linear.x = self.current_v
        cmd.angular.z = self.current_w
        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        self.current_v = 0.0
        self.current_w = 0.0
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = AINavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
