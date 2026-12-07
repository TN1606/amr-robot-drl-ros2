"""
ĐỒ ÁN: ROBOT DI ĐỘNG TỰ HÀNH (AMR) HAI BÁNH VI SAI - MỘT BÁNH TỰ DO
FILE: amr_drl_env.py
MÔ TẢ: Môi trường mô phỏng 2D Robot vi sai + 24 tia LiDAR + Né vật cản (Chuẩn Gymnasium API)
"""

import math
import random
import numpy as np

class AMR2DObsAvoidEnv:
    def __init__(self, room_size=6.0, num_lidar_rays=24, max_lidar_dist=3.5):
        self.room_size = room_size
        self.num_rays = num_lidar_rays
        self.max_dist = max_lidar_dist
        self.dt = 0.1  # 10Hz chu kỳ lấy mẫu giống RPLIDAR thật
        
        # Kích thước robot thật
        self.robot_radius = 0.15  # Bán kính bao an toàn 15cm
        
        # Không gian hành động rời rạc (5 hành động thực tế):
        # [v (m/s), omega (rad/s)]
        # BẢNG NÀY LÀ NGUỒN CHUẨN: ros2_node_ai_navigator.py phải dùng đúng
        # các giá trị dưới đây, nếu không model sẽ suy luận sai trên xe thật.
        self.actions = [
            (0.18, 0.0),    # 0: Tiến thẳng
            (0.15, 0.5),    # 1: Tiến cua trái
            (0.15, -0.5),   # 2: Tiến cua phải
            (0.0, 0.8),     # 3: Xoay trái tại chỗ
            (0.0, -0.8)     # 4: Xoay phải tại chỗ
        ]
        self.action_dim = len(self.actions)
        self.state_dim = self.num_rays  # Vector trạng thái 24 chiều
        
        self.reset()

    def reset(self):
        # Đặt robot ở vị trí ngẫu nhiên không va chạm
        self.x = random.uniform(1.0, self.room_size - 1.0)
        self.y = random.uniform(1.0, self.room_size - 1.0)
        self.theta = random.uniform(-math.pi, math.pi)
        self.step_count = 0
        
        # Sinh 5-7 chướng ngại vật ngẫu nhiên trong phòng (hình tròn bán kính 0.25 - 0.45m)
        self.obstacles = []
        # 4 bức tường xung quanh phòng
        self.walls = [
            ((0, 0), (self.room_size, 0)),
            ((self.room_size, 0), (self.room_size, self.room_size)),
            ((self.room_size, self.room_size), (0, self.room_size)),
            ((0, self.room_size), (0, 0))
        ]

        target_obstacles = random.randint(5, 7)
        attempts = 0
        while len(self.obstacles) < target_obstacles and attempts < 200:
            attempts += 1
            ox = random.uniform(1.0, self.room_size - 1.0)
            oy = random.uniform(1.0, self.room_size - 1.0)
            orad = random.uniform(0.25, 0.45)
            # Không sinh vật cản đè lên vị trí robot ban đầu
            if math.hypot(self.x - ox, self.y - oy) > (self.robot_radius + orad + 0.5):
                self.obstacles.append((ox, oy, orad))

        return self._get_lidar_state()

    def step(self, action_idx):
        self.step_count += 1
        v, omega = self.actions[action_idx]
        
        # Cập nhật động học xe vi sai
        self.x += v * math.cos(self.theta) * self.dt
        self.y += v * math.sin(self.theta) * self.dt
        self.theta += omega * self.dt
        self.theta = (self.theta + math.pi) % (2.0 * math.pi) - math.pi
        
        # Bắn tia LiDAR lấy mảng quan sát
        state = self._get_lidar_state()
        min_dist = np.min(state) * self.max_dist
        
        # Kiểm tra va chạm (Collision check)
        is_collision = False
        # Va chạm tường
        if (self.x <= self.robot_radius or self.x >= self.room_size - self.robot_radius or
            self.y <= self.robot_radius or self.y >= self.room_size - self.robot_radius):
            is_collision = True
            
        # Va chạm chướng ngại vật
        for (ox, oy, orad) in self.obstacles:
            if math.hypot(self.x - ox, self.y - oy) <= (self.robot_radius + orad):
                is_collision = True
                break
                
        # Thiết kế hàm thưởng (Reward Shaping)
        reward = 0.0
        done = False
        
        if is_collision:
            reward = -50.0  # Phạt nặng khi đâm va
            done = True
        else:
            # Thưởng khi tiến về phía trước
            reward += 1.5 * (v / 0.18)
            # Thưởng sinh tồn mỗi bước đi an toàn
            reward += 0.05
            
            # Phạt khi tiến quá gần vật cản (< 0.40m)
            if min_dist < 0.40:
                reward -= 3.0 * (0.40 - min_dist)
                
            # Phạt nhẹ khi xoay tại chỗ quá nhiều
            if v == 0.0:
                reward -= 0.05
                
            if self.step_count >= 500: # Kết thúc tập huấn luyện sau 500 bước thành công
                done = True
                reward += 10.0 # Thưởng hoàn thành bài thi
                
        return state, reward, done, {}

    def _get_lidar_state(self):
        """
        Bắn 24 tia LiDAR 360 độ từ tâm xe, trả về vector khoảng cách chuẩn hóa [0, 1]
        Quy ước góc: angle_k = -pi + k*2*pi/24 (tia 0 = phía sau, tia 12 = phía trước).
        ros2_node_ai_navigator.py lấy mẫu đúng quy ước này trên /scan thật.
        """
        angles = np.linspace(-math.pi, math.pi, self.num_rays, endpoint=False)
        ranges = []
        
        for angle in angles:
            global_angle = self.theta + angle
            ray_dx = math.cos(global_angle)
            ray_dy = math.sin(global_angle)
            
            min_hit = self.max_dist
            
            # 1. Giao với 4 bức tường
            # X = 0
            if ray_dx < 0:
                d = -self.x / ray_dx
                if 0 <= self.y + d * ray_dy <= self.room_size:
                    min_hit = min(min_hit, d)
            # X = room_size
            if ray_dx > 0:
                d = (self.room_size - self.x) / ray_dx
                if 0 <= self.y + d * ray_dy <= self.room_size:
                    min_hit = min(min_hit, d)
            # Y = 0
            if ray_dy < 0:
                d = -self.y / ray_dy
                if 0 <= self.x + d * ray_dx <= self.room_size:
                    min_hit = min(min_hit, d)
            # Y = room_size
            if ray_dy > 0:
                d = (self.room_size - self.y) / ray_dy
                if 0 <= self.x + d * ray_dx <= self.room_size:
                    min_hit = min(min_hit, d)
                    
            # 2. Giao với các chướng ngại vật hình tròn (Ray-Sphere intersection)
            for (ox, oy, orad) in self.obstacles:
                dx = self.x - ox
                dy = self.y - oy
                b = 2.0 * (dx * ray_dx + dy * ray_dy)
                c = dx * dx + dy * dy - orad * orad
                delta = b * b - 4.0 * c
                if delta >= 0:
                    d1 = (-b - math.sqrt(delta)) / 2.0
                    if 0 < d1 < min_hit:
                        min_hit = d1
                        
            ranges.append(min_hit / self.max_dist) # Chuẩn hóa [0.0, 1.0]
            
        return np.array(ranges, dtype=np.float32)
