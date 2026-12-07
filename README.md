# Autonomous Mobile Robot (AMR) — DRL Navigation, ROS 2 & ESP32-S3 PID

Hệ thống Robot di động tự hành (AMR) hai bánh vi sai — một bánh tự do kết hợp **Deep Reinforcement Learning (PyTorch → ONNX)**, **ROS 2 trên Raspberry Pi 4**, **Web Dashboard điều khiển & SLAM thời gian thực**, mô phỏng **Động học / Pure Pursuit**, và **Firmware điều khiển động cơ vòng kín PID trên ESP32-S3**.

---

## Kiến trúc & Thành phần chính

- **Sim-to-Real DRL Navigation (`AMR_Simulation_DRL/`):**
  - Môi trường mô phỏng 2D ray-casting 24 tia LiDAR (`amr_drl_env.py`), huấn luyện mạng DQN (`train_drl.py`), xuất mô hình PyTorch (`amr_drl_model.pth`) sang ONNX siêu nhẹ (`amr_policy.onnx`) để suy luận trực tiếp trên Raspberry Pi 4 với `onnxruntime`.
  - Mô phỏng động học thuận/nghịch & ma trận Jacobian (`kinematics_sim.py`).
  - Web Dashboard giám sát & điều khiển (`web_dashboard/server.py`, `static/index.html`) tích hợp bản đồ SLAM và Safety Gate (`/cmd_vel_ai` → `/cmd_vel_safe`).
- **Triển khai ROS 2 trên Raspberry Pi 4 (`Source_Code_Pi4_Final/`):**
  - `ros2_node_ai_navigator.py`: Node điều hướng né vật cản dùng ONNX Runtime với hành lang va chạm, min-pooling 24 vùng, lọc mất tia cục bộ và Virtual Bumper (`/odom` Stall Recovery).
  - `base_controller_node.py`: Cầu nối ROS 2 ↔ ESP32-S3 qua Serial (`/dev/ttyACM0`) đồng bộ setpoint và xử lý đảo chiều tức thời.
- **Điều khiển động cơ vòng kín PID (`ESP32S3_DualWheel_PID_Test/`):**
  - Firmware PlatformIO cho ESP32-S3 N16R8 + 2x cầu H BTS7960 (PWM 20 kHz) + Encoder Hall 4X qua PCNT phần cứng (`firmware/src/main.cpp`).
  - Web Serial Dashboard (`robot_dashboard.html`) và ứng dụng PC Python (`pc_app/dual_wheel_pid_app.py`) để tune PID trực tiếp.
- **Tài liệu kỹ thuật & Mô phỏng (`TaiLieu_ThamKhao_DongHoc/`):**
  - Báo cáo cơ sở lý thuyết động học và mô phỏng bám quỹ đạo Pure Pursuit (`clo1_theory_simulation.py`).

---

## Kết quả mô phỏng & Giao diện

### Quá trình huấn luyện DRL (DQN)
![DRL Learning Curve](AMR_Simulation_DRL/drl_learning_curve.png)

### Kiểm thử quỹ đạo né vật cản 2D
![DRL Test Trajectory](AMR_Simulation_DRL/drl_test_trajectory.png)

### Web Dashboard điều khiển & bản đồ SLAM
![Web Dashboard](AMR_Simulation_DRL/web_dashboard/dashboard_preview.png)

---

## Cấu trúc thư mục

```text
├── AMR_Simulation_DRL/           # Môi trường mô phỏng, huấn luyện DQN, export ONNX & Web Dashboard
│   ├── amr_drl_env.py            # Môi trường 2D LiDAR 24 tia
│   ├── train_drl.py              # Huấn luyện Deep Q-Network
│   ├── export_and_plot.py        # Xuất ONNX & vẽ đồ thị kết quả
│   ├── kinematics_sim.py         # Mô phỏng động học thuận/nghịch & Jacobian
│   ├── ros2_node_ai_navigator.py # ROS 2 AI Navigator node
│   ├── amr_policy.onnx           # Mô hình ONNX nhẹ cho Raspberry Pi 4
│   └── web_dashboard/            # Backend & UI giám sát robot
├── Source_Code_Pi4_Final/        # Mã nguồn đã đồng bộ & kiểm thử thực tế trên Raspberry Pi 4
│   ├── ros2_node_ai_navigator.py
│   └── base_controller_node.py
├── ESP32S3_DualWheel_PID_Test/   # Firmware PlatformIO ESP32-S3, Web Serial & PC app tune PID
└── TaiLieu_ThamKhao_DongHoc/     # Tài liệu lý thuyết động học & Pure Pursuit
```

---

## Hướng dẫn chạy nhanh

### 1. Chạy mô phỏng & huấn luyện DRL
```bash
cd AMR_Simulation_DRL
pip install -r requirements.txt
python kinematics_sim.py
python train_drl.py
python export_and_plot.py
```

### 2. Chạy Web Dashboard mô phỏng/giám sát
```bash
cd AMR_Simulation_DRL/web_dashboard
python server.py
```

### 3. Triển khai trên Raspberry Pi 4 (ROS 2)
Xem hướng dẫn chi tiết từng bước tại [`AMR_Simulation_DRL/HUONG_DAN_TRIEN_KHAI_PI4.md`](AMR_Simulation_DRL/HUONG_DAN_TRIEN_KHAI_PI4.md) và [`Source_Code_Pi4_Final/README_PI4_FINAL.txt`](Source_Code_Pi4_Final/README_PI4_FINAL.txt).

### 4. Nạp Firmware PID ESP32-S3
Mở thư mục `ESP32S3_DualWheel_PID_Test/ESP32S3_DualWheel_PID_Test/firmware/` bằng PlatformIO để build và nạp lên ESP32-S3, sau đó mở `robot_dashboard.html` trên trình duyệt hỗ trợ Web Serial API để giám sát và tune PID.
