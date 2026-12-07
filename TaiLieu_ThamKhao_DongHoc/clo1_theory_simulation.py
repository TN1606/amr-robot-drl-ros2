#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MÔ PHỎNG ĐỘNG HỌC & THUẬT TOÁN BÁM ĐƯỜNG PURE PURSUIT (CLO1)
Khớp chuẩn 100% với tài liệu: "Báo cáo cơ sở lý thuyết và Đề xuất mô phỏng"
Đề tài: Nghiên cứu động học, mô phỏng và điều khiển Robot di động tự hành (AMR) hai bánh vi sai né vật cản

Tạo ra 4 đồ thị chuẩn mực:
- Hinh 1: Quỹ đạo 3 lệnh chuyển động chuẩn (Tiến thẳng, Quay tại chỗ, Đi theo cung)
- Hinh 2: Tốc độ bánh xe n_L, n_R (vòng/phút) tính từ Động học nghịch (IK)
- Hinh 3: Phân tích độ nhạy - Sai số định vị Odometry khi dùng sai khoảng cách tâm bánh b
- Hinh 4: Mô phỏng bám quỹ đạo Pure Pursuit trong mô hình lý tưởng không có vật cản
"""

import math
import os
import sys
import numpy as np
import matplotlib.pyplot as plt

if sys.stdout.encoding != 'utf-8':
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

# Thiết lập thư mục lưu ảnh
OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))

# -------------------------------------------------------------
# CÁC THAM SỐ ĐẦU VÀO MÔ PHỎNG (Bảng 0.2 của báo cáo)
# -------------------------------------------------------------
r = 0.0325        # Bán kính bánh xe r = 32.5 mm (D = 65 mm)
b = 0.213         # Khoảng cách giữa 2 tâm bánh xe b = 213 mm
dt = 0.01         # Chu kỳ tích phân dt = 0.01 s
v_d = 0.25        # Vận tốc dài thiết kế = 0.25 m/s

# =============================================================
# HÀM TÍCH PHÂN CUNG TRÒN CHÍNH XÁC (Công thức 2.1)
# =============================================================
def integrate_step(x, y, theta, v, omega, dt):
    if abs(omega) < 1e-6:
        x_next = x + v * dt * math.cos(theta)
        y_next = y + v * dt * math.sin(theta)
        theta_next = theta
    else:
        x_next = x + (v / omega) * (math.sin(theta + omega * dt) - math.sin(theta))
        y_next = y - (v / omega) * (math.cos(theta + omega * dt) - math.cos(theta))
        theta_next = theta + omega * dt
    return x_next, y_next, theta_next

# Động học nghịch: (v, omega) -> (omega_L, omega_R) theo (1.3)
def inverse_kinematics(v, omega, r_val=r, b_val=b):
    omega_L = (v - (b_val / 2.0) * omega) / r_val
    omega_R = (v + (b_val / 2.0) * omega) / r_val
    n_L = (omega_L * 60.0) / (2.0 * math.pi)  # vòng/phút (RPM)
    n_R = (omega_R * 60.0) / (2.0 * math.pi)
    return omega_L, omega_R, n_L, n_R

# =============================================================
# 1. BÀI THỬ 1: BA CHUYỂN ĐỘNG CHUẨN CỦA ĐỘNG HỌC VI SAI
# =============================================================
print("[1/4] Chạy mô phỏng 3 lệnh chuyển động chuẩn...")
# Kịch bản 1: Tiến thẳng v = 0.25 m/s trong 3 s
t_straight = np.arange(0, 3.0 + dt, dt)
traj_straight_x = [0.0]
traj_straight_y = [0.0]
traj_straight_th = [0.0]
for _ in range(len(t_straight) - 1):
    nx, ny, nth = integrate_step(traj_straight_x[-1], traj_straight_y[-1], traj_straight_th[-1], 0.25, 0.0, dt)
    traj_straight_x.append(nx)
    traj_straight_y.append(ny)
    traj_straight_th.append(nth)

# Kịch bản 2: Quay tại chỗ v = 0, omega = 0.6 rad/s trong pi/omega s
T_rot = math.pi / 0.6  # ~ 5.236 s
t_rot = np.arange(0, T_rot + dt, dt)
traj_rot_x = [0.0]
traj_rot_y = [0.0]
traj_rot_th = [0.0]
for _ in range(len(t_rot) - 1):
    nx, ny, nth = integrate_step(traj_rot_x[-1], traj_rot_y[-1], traj_rot_th[-1], 0.0, 0.6, dt)
    traj_rot_x.append(nx)
    traj_rot_y.append(ny)
    traj_rot_th.append(nth)

# Kịch bản 3: Đi theo cung v = 0.20 m/s, omega = 0.40 rad/s trong 5 s
t_arc = np.arange(0, 5.0 + dt, dt)
traj_arc_x = [0.0]
traj_arc_y = [0.0]
traj_arc_th = [0.0]
for _ in range(len(t_arc) - 1):
    nx, ny, nth = integrate_step(traj_arc_x[-1], traj_arc_y[-1], traj_arc_th[-1], 0.20, 0.40, dt)
    traj_arc_x.append(nx)
    traj_arc_y.append(ny)
    traj_arc_th.append(nth)

print(f"  -> Kết quả cuối tiến thẳng: ({traj_straight_x[-1]:.3f}, {traj_straight_y[-1]:.3f}, {traj_straight_th[-1]:.2f})")
print(f"  -> Kết quả cuối quay tại chỗ: ({traj_rot_x[-1]:.3f}, {traj_rot_y[-1]:.3f}, {math.degrees(traj_rot_th[-1]):.1f} deg)")
print(f"  -> Kết quả cuối đi theo cung: ({traj_arc_x[-1]:.3f}, {traj_arc_y[-1]:.3f}, {traj_arc_th[-1]:.2f} rad)")

# VẼ HÌNH 1: QUỸ ĐẠO MÔ PHỎNG 3 LỆNH CHUẨN
plt.figure(figsize=(7, 6))
plt.plot(traj_straight_x, traj_straight_y, 'tab:blue', linewidth=2.5, label='Đi thẳng (0,25 m/s)')
plt.plot(traj_rot_x, traj_rot_y, 'tab:orange', linewidth=2.5, label='Quay tại chỗ (0,6 rad/s)')
plt.plot(traj_arc_x, traj_arc_y, 'tab:green', linewidth=2.5, label='Đi theo cung (v=0,20; ω=0,40)')
plt.plot(0, 0, 'kx', markersize=9, markeredgewidth=2, label='Điểm xuất phát')
plt.plot(traj_straight_x[-1], traj_straight_y[-1], 'o', color='tab:blue', markersize=6)
plt.plot(traj_arc_x[-1], traj_arc_y[-1], 'o', color='tab:green', markersize=6)
plt.title('Mô phỏng động học - 3 lệnh chuyển động chuẩn', fontsize=11, fontweight='bold', pad=10)
plt.xlabel('X (m)', fontsize=10)
plt.ylabel('Y (m)', fontsize=10)
plt.xlim([-0.4, 1.1])
plt.ylim([-0.05, 0.75])
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='upper right', fontsize=9)
plt.tight_layout()
fig1_path = os.path.join(OUTPUT_DIR, 'hinh1_quy_dao_3_chuyen_dong_chuan.png')
plt.savefig(fig1_path, dpi=300)
plt.close()

# =============================================================
# VẼ HÌNH 2: TỐC ĐỘ BÁNH XE TÍNH TỪ ĐỘNG HỌC NGƯỢC (RPM)
# =============================================================
print("[2/4] Vẽ đồ thị tốc độ bánh xe từ động học ngược...")
# Chuỗi lệnh nối tiếp: 0-2.5s: Đi thẳng; 2.5-5.2s: Quay tại chỗ; 5.2-10.5s: Đi theo cung
t_seq = []
rpm_L_seq = []
rpm_R_seq = []

# Giai đoạn 1: Tiến thẳng (0 -> 2.5s)
_, _, nL1, nR1 = inverse_kinematics(0.25, 0.0)
# Giai đoạn 2: Quay tại chỗ (2.5 -> 5.2s)
_, _, nL2, nR2 = inverse_kinematics(0.0, 0.6)
# Giai đoạn 3: Đi theo cung (5.2 -> 10.5s)
_, _, nL3, nR3 = inverse_kinematics(0.20, 0.40)

time_points = [0.0, 2.5, 2.5001, 5.2, 5.2001, 10.5]
rpm_L_vals = [nL1, nL1, nL2, nL2, nL3, nL3]
rpm_R_vals = [nR1, nR1, nR2, nR2, nR3, nR3]

plt.figure(figsize=(7.5, 4.2))
plt.plot(time_points, rpm_L_vals, 'tab:blue', linewidth=2.2, label='Bánh trái $n_L$')
plt.plot(time_points, rpm_R_vals, 'tab:orange', linewidth=2.2, label='Bánh phải $n_R$')
plt.axhline(0, color='gray', linestyle='-', linewidth=0.8)
plt.title('Lệnh bánh xe tính từ động học ngược', fontsize=11, fontweight='bold', pad=10)
plt.xlabel('Thời gian (s)', fontsize=10)
plt.ylabel('Tốc độ đặt (vòng/phút)', fontsize=10)
plt.xlim([-0.5, 11.0])
plt.ylim([-30, 85])
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='lower left', fontsize=9.5)
plt.tight_layout()
fig2_path = os.path.join(OUTPUT_DIR, 'hinh2_toc_do_banh_dong_hoc_nguoc.png')
plt.savefig(fig2_path, dpi=300)
plt.close()

# =============================================================
# 2. BÀI THỬ 2: ĐỘ NHẠY THAM SỐ KHOẢNG CÁCH TÂM BÁNH (HÌNH 3)
# =============================================================
print("[3/4] Chạy mô phỏng độ nhạy sai số tham số b...")
# Xe thật dùng b = 0.213 m; Bộ odometry dùng b_hat = 0.200 m
# Cùng lệnh v = 0.20 m/s, omega = 0.40 rad/s trong 8s
b_true = 0.213
b_hat = 0.200
v_cmd = 0.20
w_cmd = 0.40
t_sens = np.arange(0, 8.0 + dt, dt)

# Quỹ đạo thực tế (mô hình gốc)
x_true, y_true, th_true = [0.0], [0.0], [0.0]
for _ in range(len(t_sens) - 1):
    nx, ny, nth = integrate_step(x_true[-1], y_true[-1], th_true[-1], v_cmd, w_cmd, dt)
    x_true.append(nx)
    y_true.append(ny)
    th_true.append(nth)

# Odometry nhận xung từ bánh xe (tốc độ bánh tạo ra bởi b_true nhưng tính lại bằng b_hat)
wL_true, wR_true, _, _ = inverse_kinematics(v_cmd, w_cmd, r_val=r, b_val=b_true)
# Odometry tính lại v_odom và w_odom theo b_hat:
v_odom = (r / 2.0) * (wR_true + wL_true)
w_odom = (r / b_hat) * (wR_true - wL_true)

x_odom, y_odom, th_odom = [0.0], [0.0], [0.0]
for _ in range(len(t_sens) - 1):
    nx, ny, nth = integrate_step(x_odom[-1], y_odom[-1], th_odom[-1], v_odom, w_odom, dt)
    x_odom.append(nx)
    y_odom.append(ny)
    th_odom.append(nth)

pos_err = math.hypot(x_true[-1] - x_odom[-1], y_true[-1] - y_odom[-1])
angle_err_deg = abs(math.degrees(th_true[-1] - th_odom[-1]))
print(f"  -> Sai số vị trí cuối: {pos_err:.3f} m (Tài liệu báo 0.122 m)")
print(f"  -> Sai số góc cuối: {angle_err_deg:.1f} độ (Tài liệu báo 11.9 độ)")

# VẼ HÌNH 3: SAI SỐ ĐỊNH VỊ DO DÙNG SAI b
plt.figure(figsize=(7, 6))
plt.plot(x_true, y_true, 'tab:blue', linewidth=2.5, label='Mô hình gốc: b = 0,213 m (giả thiết)')
plt.plot(x_odom, y_odom, 'tab:orange', linestyle='--', linewidth=2.5, label='Odometry dùng nhầm b = 0,200 m')
plt.plot(0, 0, 'kx', markersize=9, markeredgewidth=2)
plt.title('Sai số định vị khi nhập sai khoảng cách tâm bánh', fontsize=11, fontweight='bold', pad=10)
plt.xlabel('X (m)', fontsize=10)
plt.ylabel('Y (m)', fontsize=10)
plt.xlim([-1.0, 1.2])
plt.ylim([-0.05, 1.1])
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='upper right', fontsize=9)
plt.tight_layout()
fig3_path = os.path.join(OUTPUT_DIR, 'hinh3_sai_so_dinh_vi_do_sai_b.png')
plt.savefig(fig3_path, dpi=300)
plt.close()

# =============================================================
# 3. BÀI THỬ 3: BÁM QUỸ ĐẠO PURE PURSUIT (HÌNH 4)
# =============================================================
print("[4/4] Chạy mô phỏng bám quỹ đạo Pure Pursuit...")
# Đường tham chiếu: (0, 0) -> (0.9, 0) -> (1.6, 0.7) -> (2.45, 0.7)
waypoints = np.array([
    [0.0, 0.0],
    [0.9, 0.0],
    [1.6, 0.7],
    [2.45, 0.7]
])

# Sinh đường tham chiếu mịn dày đặc
ref_points = []
for i in range(len(waypoints) - 1):
    p1 = waypoints[i]
    p2 = waypoints[i+1]
    dist = np.linalg.norm(p2 - p1)
    num_pts = int(dist / 0.01)
    for s in np.linspace(0, 1, num_pts, endpoint=False):
        ref_points.append(p1 + s * (p2 - p1))
ref_points.append(waypoints[-1])
ref_points = np.array(ref_points)

# Cấu hình Pure Pursuit (Mục 3.3):
L_d = 0.32          # Khoảng nhìn trước Lookahead distance = 0.32 m
v_max = 0.22        # Vận tốc tối đa v <= 0.22 m/s
w_max = 0.85        # Giới hạn góc quay |w| <= 0.85 rad/s

# Tư thế đầu: (-0.12, -0.08, 0.15 rad)
x_pp, y_pp, th_pp = -0.12, -0.08, 0.15
pp_traj_x = [x_pp]
pp_traj_y = [y_pp]
pp_traj_th = [th_pp]

goal_pt = waypoints[-1]
reached = False
step_count = 0
max_steps = 2500

while not reached and step_count < max_steps:
    step_count += 1
    # Tìm điểm mục tiêu trên đường cách xe khoảng L_d
    curr_pos = np.array([x_pp, y_pp])
    dists_to_ref = np.linalg.norm(ref_points - curr_pos, axis=1)
    
    # Tìm các điểm phía trước xe
    lookahead_pt = None
    for idx in range(len(ref_points)):
        d = dists_to_ref[idx]
        if d >= L_d:
            # Kiểm tra xem điểm này có ở phía trước không
            vec = ref_points[idx] - curr_pos
            angle_to_pt = math.atan2(vec[1], vec[0])
            alpha_test = angle_to_pt - th_pp
            alpha_test = math.atan2(math.sin(alpha_test), math.cos(alpha_test))
            if abs(alpha_test) < math.pi / 2.0:
                lookahead_pt = ref_points[idx]
                break
                
    if lookahead_pt is None:
        lookahead_pt = ref_points[-1]

    # Tính góc lệch alpha và độ cong kappa theo (3.2)
    vec = lookahead_pt - curr_pos
    angle_to_goal = math.atan2(vec[1], vec[0])
    alpha = angle_to_goal - th_pp
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    
    kappa = (2.0 * math.sin(alpha)) / L_d
    w_cmd = v_max * kappa
    w_cmd = max(-w_max, min(w_max, w_cmd))
    
    # Giảm tốc khi gần đích
    dist_to_final = np.linalg.norm(curr_pos - goal_pt)
    v_curr = v_max if dist_to_final > 0.20 else max(0.05, v_max * (dist_to_final / 0.20))
    
    if dist_to_final < 0.05:
        reached = True
        
    x_pp, y_pp, th_pp = integrate_step(x_pp, y_pp, th_pp, v_curr, w_cmd, dt)
    pp_traj_x.append(x_pp)
    pp_traj_y.append(y_pp)
    pp_traj_th.append(th_pp)

final_dist_err = np.linalg.norm(np.array([pp_traj_x[-1], pp_traj_y[-1]]) - goal_pt)
print(f"  -> Lỗi tới đích cuối: {final_dist_err:.3f} m (Tài liệu báo 0.045 m)")

# VẼ HÌNH 4: KẾT QUẢ BÁM QUỸ ĐẠO PURE PURSUIT
plt.figure(figsize=(8, 5.2))
plt.plot(ref_points[:, 0], ref_points[:, 1], 'tab:blue', linestyle='--', linewidth=2.0, label='Đường tham chiếu (waypoints)')
plt.plot(pp_traj_x, pp_traj_y, 'tab:orange', linewidth=2.5, label='Robot - Pure Pursuit (mô phỏng)')
plt.plot(waypoints[:, 0], waypoints[:, 1], 's', color='tab:blue', markersize=6, label='Waypoint')
plt.plot(-0.12, -0.08, 'rx', markersize=8, markeredgewidth=2)
plt.title('Mô phỏng bám quỹ đạo Pure Pursuit (không vật cản)', fontsize=11, fontweight='bold', pad=10)
plt.xlabel('X (m)', fontsize=10)
plt.ylabel('Y (m)', fontsize=10)
plt.xlim([-0.3, 2.7])
plt.ylim([-0.3, 0.95])
plt.grid(True, linestyle=':', alpha=0.6)
plt.legend(loc='upper right', fontsize=9)
plt.tight_layout()
fig4_path = os.path.join(OUTPUT_DIR, 'hinh4_bam_quy_dao_pure_pursuit.png')
plt.savefig(fig4_path, dpi=300)
plt.close()

print("[HOÀN TẤT] Đã xuất toàn bộ 4 hình ảnh mô phỏng chuẩn mực vào thư mục!")
