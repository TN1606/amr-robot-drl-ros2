THÔNG TIN MÃ NGUỒN CUỐI CÙNG TRÊN RASPBERRY PI 4 (02/12/2026)
=================================================================

1. Hai file đã đồng bộ chuẩn 100% đúng bản đã nạp & kiểm thử chạy thực tế
   trên Raspberry Pi 4 (192.168.1.32) ngày 02/12/2026:
   - ros2_node_ai_navigator.py
     + Bản nâng cấp cuối: tốc độ (0.26 / 0.22 m/s, xoay 0.95 rad/s),
       hành lang va chạm chữ nhật 33 cm (|y| <= 0.165 m),
       min-pooling 24 vùng (+/-7.5 độ) chống lọt vật cản mỏng,
       lọc mất tia cục bộ (chỉ fail-closed khi mất toàn vòng 360 độ < 20 tia),
       chốt hướng né có trễ (avoid_turn_dir),
       và Virtual Bumper (/odom Stall Recovery + rear_clearance > 0.32 m).
   - base_controller_node.py
     + Đã nâng set_period = 0.45 s, rpm_change_threshold = 8.0 RPM,
       và xử lý tức thời khi đảo chiều quay bánh (dir_changed) để triệt tiêu
       hiện tượng reset PID ESP32 5 Hz gây giật khựng.

2. Cấu hình Safety Gate trong ~/robot_dashboard/server.py trên Pi 4:
   - Khi đóng gói file RAR này, Raspberry Pi 4 đã tắt nguồn nên chưa kéo trực tiếp
     file server.py, slam_config.yaml và thư mục maps/autosave_latest.* từ Pi.
   - Bản server.py gốc tham khảo nằm tại:
     ..\AMR_Simulation_DRL\web_dashboard\server.py
   - Trên Pi 4 thực tế đang chạy dịch vụ systemd `robot-dashboard.service`
     với Safety Gate (/cmd_vel_ai -> /cmd_vel_safe) đã được nâng giới hạn:
       * MAX_AI_V = 0.28 m/s
       * MAX_AI_W = 1.15 rad/s
       * -p min_safety_dist:=0.28
       * -p slow_dist:=0.58
   - Ảnh chụp bản đồ SLAM thực tế mới nhất đã lưu đầy đủ tại:
     ..\VideoImagesTest\Screenshot 2026-12-02 181510.png
     ..\VideoImagesTest\Screenshot 2026-12-02 182139.png
     ..\VideoImagesTest\Screenshot 2026-12-02 183647.png
   - Bản đồ mẫu cũ (.pgm/.png/.yaml) nằm tại:
     ..\AMR_Simulation_DRL\web_dashboard\kiem_tra.png
