# HƯỚNG DẪN TRIỂN KHAI THỰC TẾ (SIM-TO-REAL) LÊN RASPBERRY PI 4 & ROBOT AMR
**Đề tài:** Nghiên cứu động học, mô phỏng và điều khiển thực nghiệm Robot di động tự hành (AMR) hai bánh vi sai - một bánh tự do né vật cản

---

## 1. TỔNG QUAN CÁC FILE ĐÃ HOÀN THIỆN (E:\DoAn_Robot_AI\Robot\AMR_Simulation_DRL)

1. **[`kinematics_sim.py`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/kinematics_sim.py):**
   - Động học thuận (Forward Kinematics), Động học nghịch (Inverse Kinematics).
   - Ma trận Jacobian $J$ và $J^{-1}$ ($\det(J) = +r^2/L = +0.005868 \neq 0$).
   - Kết quả xuất: [`kinematics_trajectories.png`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/kinematics_trajectories.png).

2. **[`amr_drl_env.py`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/amr_drl_env.py):**
   - Môi trường mô phỏng 2D ray-casting 24 tia LiDAR mô phỏng RPLIDAR A1.
   - Mỗi episode sinh ngẫu nhiên 5-7 chướng ngại vật.
   - 5 hành động rời rạc $[v, \omega]$: bảng trong file này là NGUỒN CHUẨN, node thật phải khớp.

3. **[`train_drl.py`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/train_drl.py) & [`export_and_plot.py`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/export_and_plot.py):**
   - Mạng Deep Q-Network (DQN) 24 -> 64 -> 64 -> 5.
   - File trọng số PyTorch: [`amr_drl_model.pth`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/amr_drl_model.pth).
   - File mô hình ONNX độc lập siêu nhẹ (~25.5 KB): [`amr_policy.onnx`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/amr_policy.onnx).
   - `train_drl.py` ghi lịch sử thật từng episode ra `training_history.csv`.
   - `export_and_plot.py` chỉ vẽ [`drl_learning_curve.png`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/drl_learning_curve.png) từ CSV đó. Nếu chưa có CSV, script bỏ qua và báo lỗi rõ ràng (không nội suy, không sinh nhiễu giả).
   - Đồ thị kiểm tra quỹ đạo né vật cản 2D: [`drl_test_trajectory.png`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/drl_test_trajectory.png).

4. **[`ros2_node_ai_navigator.py`](file:///E:/DoAn_Robot_AI/Robot/AMR_Simulation_DRL/ros2_node_ai_navigator.py):**
   - ROS 2 Humble node chạy trên Pi 4. Nhận `/scan`, suy luận ONNX Runtime, phát `/cmd_vel`.
   - Lấy mẫu 24 tia rời rạc theo đúng góc huấn luyện: tia 12 = thẳng trước, tia 0 = phía sau.
   - Bảng hành động trong file này phải giống hệt `amr_drl_env.py`.

5. **[`base_controller_node.py`](file:///E:/DoAn_Robot_AI/UBUNTU/serve/base_controller_node.py):**
   - Cầu nối ROS 2 <-> ESP32-S3 qua `/dev/ttyACM0`.
   - Giao thức: `SET,<L|R>,<rpm>,<kp>,<ki>,<kd>,<cpr>`, `RUN,B`, `STOP,B`, `PING`, nhận `TEL,...`.

---

## 2. QUY TRÌNH NẠP LÊN RASPBERRY PI 4

### Bước 1: Cài đặt thư viện trên Pi 4 (Ubuntu 22.04 LTS)
Mở terminal trên Pi 4 (qua SSH hoặc màn hình):
```bash
pip3 install onnxruntime numpy
```
*Lưu ý: Không cài đặt PyTorch trên Pi 4 để tránh tốn RAM và làm chậm hệ điều hành.*

### Bước 2: Chép các file sang Pi 4
Từ laptop Windows (dùng WinSCP, FileZilla hoặc lệnh `scp`):
```powershell
scp E:\DoAn_Robot_AI\Robot\AMR_Simulation_DRL\amr_policy.onnx ubuntu@<IP_RASPBERRY_PI>:~/ros2_ws/src/robot_base_controller/
scp E:\DoAn_Robot_AI\Robot\AMR_Simulation_DRL\ros2_node_ai_navigator.py ubuntu@<IP_RASPBERRY_PI>:~/ros2_ws/src/robot_base_controller/
scp E:\DoAn_Robot_AI\UBUNTU\serve\base_controller_node.py ubuntu@<IP_RASPBERRY_PI>:~/ros2_ws/src/robot_base_controller/
```

### Bước 3: Cấp quyền thực thi trên Pi 4
```bash
cd ~/ros2_ws/src/robot_base_controller/
chmod +x ros2_node_ai_navigator.py
```

### Bước 3b: Kiểm tra nhanh giao thức ESP32 trước khi chạy AI
```bash
python3 - <<'PY'
import serial, time
s = serial.Serial('/dev/ttyACM0', 115200, timeout=0.2)
s.write(b'GET\n'); time.sleep(0.1); print(s.read_all().decode(errors='ignore'))
s.write(b'SET,L,20,1.8,3.0,0.02,1967.10\nSET,R,20,1.8,3.0,0.02,1967.10\nRUN,B\n')
time.sleep(0.7); print(s.read_all().decode(errors='ignore'))
s.write(b'STOP,B\n'); print(s.read_all().decode(errors='ignore')); s.close()
PY
```
Kỳ vọng: có `CFG,...`, `OK,SET,L`, `OK,SET,R`, `OK,RUN,B`, các dòng `TEL,L,...`, và cuối cùng `OK,STOP,B`.

> **Lưu ý khi chỉnh PID:** mỗi lệnh `SET` reset khâu tích phân của firmware. Node chỉ gửi `SET` tối đa 5 lần/giây (tham số `set_period = 0.2`). Nếu bánh xe bị "nhấp nhả" theo nhịp 5 Hz, tăng `set_period` lên 0.3 - 0.5 giây khi chạy node:
> ```bash
> ros2 run robot_base_controller base_controller_node --ros-args -p set_period:=0.4
> ```


### Bước 4: Khởi chạy hệ thống trên Robot
Mở 3 terminal riêng biệt trên Pi 4 (hoặc chạy qua launch file):

- **Terminal 1: Chạy Driver RPLIDAR A1**
  ```bash
  ros2 launch rplidar_ros rplidar_a1_launch.py
  ```

- **Terminal 2: Chạy Base Controller kết nối ESP32**
  ```bash
  ros2 run robot_base_controller base_controller_node
  ```

- **Terminal 3: Khởi chạy AI Navigator Node**
  ```bash
  python3 ros2_node_ai_navigator.py
  ```

---

## 3. CẢNH BÁO AN TOÀN PHẦN CỨNG & DÂY NGUỒN (CHỐNG CHÁY DÂY MASS)

> [!CAUTION]
> **Nguyên nhân sự cố cháy dây mass đen trước đó:**
> Cực âm ($B^-$) của mạch BTS7960 bị lỏng hoặc có nội trở lớn, khiến dòng điện tải 3A - 5A của động cơ đi vòng qua dây mass mỏng của cáp USB nối ESP32 và Pi 4 (Ground Loop).

**Biện pháp bắt buộc trước khi cấp nguồn Pin:**
1. **Dây nguồn chính:** Dùng dây silicone chịu nhiệt cỡ **18 AWG hoặc 20 AWG** đấu trực tiếp từ cực âm (-) của bình ắc-quy / pin Li-ion vào chân $GND/B^-$ của driver BTS7960.
2. **Điểm chung Ground (Star Ground):** Nối mass của Pi 4, ESP32 và BTS7960 tại một điểm duy nhất (Star Topology), không mắc nối tiếp dây mass logic vào dây mass động lực.
3. **Kê bánh xe khi test lần đầu:** Đặt robot lên bệ kê để 2 bánh chủ động không chạm đất. Chạy thử AI Navigator và quan sát chiều quay của 2 bánh khi đưa tay chắn trước LiDAR. Khi chắc chắn bánh quay đúng chiều và phanh khi gặp vật cản sát thì mới thả robot xuống sàn.
