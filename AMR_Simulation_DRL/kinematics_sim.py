"""
ĐỒ ÁN: ROBOT DI ĐỘNG TỰ HÀNH (AMR) HAI BÁNH VI SAI - MỘT BÁNH TỰ DO
FILE: kinematics_sim.py
MÔ TẢ: Mô phỏng Động học Thuận (FK), Động học Nghịch (IK) và Quỹ đạo chuyển động (CLO 1 & CLO 2)
"""

import math
import os
import numpy as np
import matplotlib.pyplot as plt

BASE_DIR = os.path.dirname(os.path.realpath(__file__))

class DifferentialDriveKinematics:
    def __init__(self, wheel_radius=0.0325, track_width=0.180):
        """
        Thông số hình học xe thực tế:
        - wheel_radius (r): 0.0325 m (Đường kính bánh xe 65mm)
        - track_width (L): 0.180 m (Khoảng cách giữa 2 bánh chủ động 180mm)
        """
        self.r = wheel_radius
        self.L = track_width
        
        # Ma trận Jacobian biến đổi thuận: [v, w]^T = J * [w_L, w_R]^T
        self.J = np.array([
            [self.r / 2.0, self.r / 2.0],
            [-self.r / self.L, self.r / self.L]
        ])
        
        # Ma trận Jacobian nghịch: [w_L, w_R]^T = J_inv * [v, w]^T
        self.J_inv = np.linalg.inv(self.J)
        self.det_J = np.linalg.det(self.J)

    def inverse_kinematics(self, v, omega):
        """
        Động học nghịch (IK): Từ (v, omega) -> (RPM_L, RPM_R)
        """
        wheel_ang_vel = np.dot(self.J_inv, np.array([v, omega]))
        w_L, w_R = wheel_ang_vel[0], wheel_ang_vel[1]
        
        # Chuyển đổi từ rad/s sang RPM
        rpm_L = (w_L / (2.0 * math.pi)) * 60.0
        rpm_R = (w_R / (2.0 * math.pi)) * 60.0
        return w_L, w_R, rpm_L, rpm_R

    def forward_kinematics(self, w_L, w_R):
        """
        Động học thuận (FK): Từ (w_L, w_R) -> (v, omega)
        """
        body_vel = np.dot(self.J, np.array([w_L, w_R]))
        v, omega = body_vel[0], body_vel[1]
        return v, omega

def simulate_trajectory(trajectory_type="circle", sim_time=20.0, dt=0.05):
    """
    Mô phỏng quỹ đạo chuyển động 2D của xe vi sai trong hệ tọa độ toàn cục
    """
    model = DifferentialDriveKinematics()
    steps = int(sim_time / dt)
    
    t_history = np.zeros(steps)
    x_history = np.zeros(steps)
    y_history = np.zeros(steps)
    theta_history = np.zeros(steps)
    v_history = np.zeros(steps)
    w_history = np.zeros(steps)
    rpm_L_history = np.zeros(steps)
    rpm_R_history = np.zeros(steps)
    
    # Tư thế ban đầu: x=0, y=0, theta=0
    x, y, theta = 0.0, 0.0, 0.0
    
    for i in range(steps):
        t = i * dt
        t_history[i] = t
        
        # Tạo hàm vận tốc đặt theo loại quỹ đạo
        if trajectory_type == "circle":
            v_ref = 0.18
            w_ref = 0.60
        elif trajectory_type == "figure8":
            v_ref = 0.18
            w_ref = 0.60 * math.sin(0.4 * t)
        else: # Straight then turn
            v_ref = 0.18 if t < 10 else 0.10
            w_ref = 0.0 if t < 5 else (0.8 if t < 8 else 0.0)
            
        # Giải bài toán Động học Nghịch (IK)
        w_L, w_R, rpm_L, rpm_R = model.inverse_kinematics(v_ref, w_ref)
        
        # Giả lập đáp ứng Động học Thuận (FK) có độ trễ nhỏ
        v_act, w_act = model.forward_kinematics(w_L, w_R)
        
        # Tích phân vi phân Runge-Kutta bậc 1 (Euler)
        x += v_act * math.cos(theta) * dt
        y += v_act * math.sin(theta) * dt
        theta += w_act * dt
        theta = (theta + math.pi) % (2.0 * math.pi) - math.pi
        
        # Lưu dữ liệu
        x_history[i] = x
        y_history[i] = y
        theta_history[i] = theta
        v_history[i] = v_act
        w_history[i] = w_act
        rpm_L_history[i] = rpm_L
        rpm_R_history[i] = rpm_R

    return {
        "t": t_history, "x": x_history, "y": y_history, "theta": theta_history,
        "v": v_history, "w": w_history, "rpm_L": rpm_L_history, "rpm_R": rpm_R_history,
        "det_J": model.det_J
    }

def main():
    print("=========================================================")
    print("[RUNNING] KINEMATICS SIMULATION (CLO 1 & CLO 2)")
    print("=========================================================")
    
    model = DifferentialDriveKinematics()
    print(f"Banh kinh banh xe r: {model.r} m")
    print(f"Khoang cach vet banh L: {model.L} m")
    print(f"Dinh thuc Jacobian det(J): {model.det_J:.6f} = r^2/L != 0 (Kha nghich 100%)")
    
    # Chạy mô phỏng quỹ đạo số 8 (Lemniscate)
    data = simulate_trajectory(trajectory_type="figure8", sim_time=25.0, dt=0.05)
    
    # Vẽ đồ thị chuyên nghiệp cho báo cáo
    plt.figure(figsize=(12, 8))
    
    # Đồ thị 1: Quỹ đạo chuyển động 2D
    plt.subplot(2, 2, 1)
    plt.plot(data["x"], data["y"], 'b-', linewidth=2, label="Quỹ đạo xe chạy")
    plt.plot(data["x"][0], data["y"][0], 'go', markersize=8, label="Điểm xuất phát (0,0)")
    plt.plot(data["x"][-1], data["y"][-1], 'rs', markersize=8, label="Điểm kết thúc")
    plt.title("Quỹ đạo chuyển động 2D (Hệ tọa độ toàn cục)", fontsize=11, fontweight='bold')
    plt.xlabel("Tọa độ X (m)")
    plt.ylabel("Tọa độ Y (m)")
    plt.grid(True, linestyle="--", alpha=0.6)
    plt.axis("equal")
    plt.legend()
    
    # Đồ thị 2: Tốc độ quay 2 bánh xe (RPM)
    plt.subplot(2, 2, 2)
    plt.plot(data["t"], data["rpm_L"], 'g-', label="Bánh Trái (RPM_L)")
    plt.plot(data["t"], data["rpm_R"], 'r--', label="Bánh Phải (RPM_R)")
    plt.title("Đáp ứng tốc độ 2 bánh chủ động (Động học nghịch IK)", fontsize=11, fontweight='bold')
    plt.xlabel("Thời gian (s)")
    plt.ylabel("Tốc độ quay (vòng/phút)")
    plt.grid(True, linestyle="--", alpha=0.6)
    plt.legend()
    
    # Đồ thị 3: Vận tốc dài và vận tốc góc thân xe
    plt.subplot(2, 2, 3)
    plt.plot(data["t"], data["v"], 'b-', label="Vận tốc dài v (m/s)")
    plt.title("Vận tốc dài thân xe v(t)", fontsize=11, fontweight='bold')
    plt.xlabel("Thời gian (s)")
    plt.ylabel("v (m/s)")
    plt.grid(True, linestyle="--", alpha=0.6)
    plt.legend()
    
    # Đồ thị 4: Góc hướng Yaw (Theta)
    plt.subplot(2, 2, 4)
    plt.plot(data["t"], np.degrees(data["theta"]), 'm-', label="Góc hướng Yaw (độ)")
    plt.title("Góc hướng thân xe Theta (độ)", fontsize=11, fontweight='bold')
    plt.xlabel("Thời gian (s)")
    plt.ylabel("Theta (độ)")
    plt.grid(True, linestyle="--", alpha=0.6)
    plt.legend()
    
    plt.tight_layout()
    output_img = os.path.join(BASE_DIR, "kinematics_trajectories.png")
    plt.savefig(output_img, dpi=300)
    print(f"[SUCCESS] Exported trajectory plot: {output_img}")

if __name__ == "__main__":
    main()
