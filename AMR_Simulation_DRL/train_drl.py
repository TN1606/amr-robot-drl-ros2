"""
ĐỒ ÁN: ROBOT DI ĐỘNG TỰ HÀNH (AMR) HAI BÁNH VI SAI - MỘT BÁNH TỰ DO
FILE: train_drl.py
MÔ TẢ: Huấn luyện Deep Reinforcement Learning (DQN) né vật cản trên Laptop (Ryzen 9 & RTX)
"""

import os
import sys
import csv
import random
import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim
from collections import deque
import matplotlib.pyplot as plt

from amr_drl_env import AMR2DObsAvoidEnv

# Windows console mac dinh la cp1252 -> torch.onnx in emoji lam crash.
if hasattr(sys.stdout, 'reconfigure'):
    sys.stdout.reconfigure(encoding='utf-8')
if hasattr(sys.stderr, 'reconfigure'):
    sys.stderr.reconfigure(encoding='utf-8')

BASE_DIR = os.path.dirname(os.path.realpath(__file__))

# 1. Định nghĩa Mạng Nơ-ron Q-Network siêu nhẹ (phù hợp suy luận trên Pi 4)
class QNetwork(nn.Module):
    def __init__(self, state_dim=24, action_dim=5):
        super(QNetwork, self).__init__()
        self.net = nn.Sequential(
            nn.Linear(state_dim, 64),
            nn.ReLU(),
            nn.Linear(64, 64),
            nn.ReLU(),
            nn.Linear(64, action_dim)
        )

    def forward(self, x):
        return self.net(x)

# 2. Bộ nhớ lưu trữ kinh nghiệm (Replay Buffer)
class ReplayBuffer:
    def __init__(self, capacity=20000):
        self.buffer = deque(maxlen=capacity)

    def push(self, state, action, reward, next_state, done):
        self.buffer.append((state, action, reward, next_state, done))

    def sample(self, batch_size):
        batch = random.sample(self.buffer, batch_size)
        states, actions, rewards, next_states, dones = zip(*batch)
        return (
            torch.tensor(np.array(states), dtype=torch.float32),
            torch.tensor(actions, dtype=torch.long),
            torch.tensor(rewards, dtype=torch.float32),
            torch.tensor(np.array(next_states), dtype=torch.float32),
            torch.tensor(dones, dtype=torch.float32)
        )

    def __len__(self):
        return len(self.buffer)

def train_agent(num_episodes=400, batch_size=64, gamma=0.98, lr=1e-3):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"[DRL TRAINING] Using device: {device} ({torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU'})")

    env = AMR2DObsAvoidEnv(room_size=6.0, num_lidar_rays=24, max_lidar_dist=3.5)
    
    policy_net = QNetwork(env.state_dim, env.action_dim).to(device)
    target_net = QNetwork(env.state_dim, env.action_dim).to(device)
    target_net.load_state_dict(policy_net.state_dict())
    target_net.eval()

    optimizer = optim.Adam(policy_net.parameters(), lr=lr)
    loss_fn = nn.MSELoss()
    replay_buffer = ReplayBuffer(capacity=30000)

    epsilon = 1.0
    epsilon_min = 0.05
    epsilon_decay = 0.992

    episode_rewards = []
    success_steps = []
    episode_epsilons = []

    print("=========================================================")
    print("[START] BAT DAU HUAN LUYEN DRL CHO ROBOT NE VAT CAN...")
    print("=========================================================")

    for episode in range(1, num_episodes + 1):
        state = env.reset()
        total_reward = 0.0
        done = False

        while not done:
            # Epsilon-greedy action selection
            if random.random() < epsilon:
                action = random.randrange(env.action_dim)
            else:
                with torch.no_grad():
                    state_t = torch.tensor(state, dtype=torch.float32).unsqueeze(0).to(device)
                    q_vals = policy_net(state_t)
                    action = q_vals.argmax().item()

            next_state, reward, done, _ = env.step(action)
            replay_buffer.push(state, action, reward, next_state, done)
            state = next_state
            total_reward += reward

            # Huấn luyện mạng nơ-ron từ Replay Buffer
            if len(replay_buffer) >= batch_size:
                b_states, b_actions, b_rewards, b_next_states, b_dones = replay_buffer.sample(batch_size)
                b_states = b_states.to(device)
                b_actions = b_actions.to(device)
                b_rewards = b_rewards.to(device)
                b_next_states = b_next_states.to(device)
                b_dones = b_dones.to(device)

                # Q(s, a)
                q_values = policy_net(b_states).gather(1, b_actions.unsqueeze(1)).squeeze(1)

                # Target Q = r + gamma * max Q(s', a') * (1 - done)
                with torch.no_grad():
                    max_next_q = target_net(b_next_states).max(1)[0]
                    target_q = b_rewards + (gamma * max_next_q * (1.0 - b_dones))

                loss = loss_fn(q_values, target_q)

                optimizer.zero_grad()
                loss.backward()
                optimizer.step()

        # Giảm epsilon sau mỗi episode
        epsilon = max(epsilon_min, epsilon * epsilon_decay)

        # Cập nhật Target Network định kỳ mỗi 5 episodes
        if episode % 5 == 0:
            target_net.load_state_dict(policy_net.state_dict())

        episode_rewards.append(total_reward)
        success_steps.append(env.step_count)
        episode_epsilons.append(epsilon)

        if episode % 20 == 0 or episode == 1:
            avg_rew = np.mean(episode_rewards[-20:])
            avg_steps = np.mean(success_steps[-20:])
            print(f"Episode {episode:3d}/{num_episodes} | Avg Reward: {avg_rew:6.1f} | Avg Steps: {avg_steps:5.1f} | Epsilon: {epsilon:.2f}")

    print("=========================================================")
    print("[SUCCESS] HUAN LUYEN HOAN TAT!")
    print("=========================================================")

    # Lưu lịch sử huấn luyện THẬT để export_and_plot.py vẽ lại (không nội suy)
    history_path = os.path.join(BASE_DIR, "training_history.csv")
    with open(history_path, "w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["episode", "reward", "steps", "epsilon"])
        for idx, (rew, steps, eps) in enumerate(
            zip(episode_rewards, success_steps, episode_epsilons), start=1
        ):
            writer.writerow([idx, f"{rew:.4f}", steps, f"{eps:.6f}"])
    print(f"-> Da luu lich su huan luyen: {history_path}")

    # Lưu trọng số mô hình PyTorch
    model_path = os.path.join(BASE_DIR, "amr_drl_model.pth")
    torch.save(policy_net.state_dict(), model_path)
    print(f"-> Da luu weights: {model_path}")

    # Xuất mô hình sang định dạng ONNX (Chuẩn hóa Sim-to-Real cho Pi 4)
    onnx_path = os.path.join(BASE_DIR, "amr_policy.onnx")
    dummy_input = torch.randn(1, 24, dtype=torch.float32).to(device)
    policy_net.eval()
    torch.onnx.export(
        policy_net,
        dummy_input,
        onnx_path,
        export_params=True,
        opset_version=14,
        input_names=['lidar_rays_24'],
        output_names=['q_values_5'],
        dynamic_axes={'lidar_rays_24': {0: 'batch_size'}, 'q_values_5': {0: 'batch_size'}},
        # dynamo=False -> file .onnx duy nhat, khong sinh them .onnx.data
        # (tren Pi chi can chep 1 file la chay duoc).
        dynamo=False
    )
    print(f"-> Da xuat mo hinh ONNX: {onnx_path}")

    # Vẽ biểu đồ học tập (Learning Curve) cho báo cáo
    plt.figure(figsize=(10, 5))
    plt.plot(episode_rewards, 'b-', alpha=0.3, label="Phan thuong tung tap (Episode Reward)")
    
    # Đường trung bình trượt 20 tập
    window = 20
    if len(episode_rewards) >= window:
        smooth_rewards = np.convolve(episode_rewards, np.ones(window)/window, mode='valid')
        plt.plot(range(window-1, len(episode_rewards)), smooth_rewards, 'r-', linewidth=2, label="Trung binh truot 20 tap")
        
    plt.title("Do thi hoi tu ham thuong Deep Reinforcement Learning (CLO 2)", fontsize=12, fontweight='bold')
    plt.xlabel("Tap huan luyen (Episode)")
    plt.ylabel("Diem thuong (Total Reward)")
    plt.grid(True, linestyle="--", alpha=0.6)
    plt.legend()
    plt.tight_layout()
    curve_img = os.path.join(BASE_DIR, "drl_learning_curve.png")
    plt.savefig(curve_img, dpi=300)
    print(f"-> Da luu bieu do hoi tu: {curve_img}")

if __name__ == "__main__":
    train_agent(num_episodes=250, batch_size=64)
