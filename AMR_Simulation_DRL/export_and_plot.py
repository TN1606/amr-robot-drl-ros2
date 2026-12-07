"""
DO AN: ROBOT DI DONG TU HANH (AMR) HAI BANH VI SAI - MOT BANH TU DO
FILE: export_and_plot.py
MO TA: Xuat mo hinh sang ONNX, kiem tra suy luan ONNXRuntime,
      ve do thi hoi tu ham thuong (Learning Curve) va quy dao tranh vat can 2D.
"""

import os
import sys
import csv
import math
import numpy as np

# Dam bao terminal Windows xu ly duoc ky tu Unicode tu PyTorch
if hasattr(sys.stdout, 'reconfigure'):
    sys.stdout.reconfigure(encoding='utf-8')
if hasattr(sys.stderr, 'reconfigure'):
    sys.stderr.reconfigure(encoding='utf-8')

import torch
import torch.nn as nn
import onnxruntime as ort
import matplotlib.pyplot as plt

from amr_drl_env import AMR2DObsAvoidEnv

BASE_DIR = os.path.dirname(os.path.realpath(__file__))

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

def export_onnx_and_verify():
    weights_path = os.path.join(BASE_DIR, "amr_drl_model.pth")
    onnx_path = os.path.join(BASE_DIR, "amr_policy.onnx")

    print("[1/3] Loading PyTorch weights from:", weights_path)
    model = QNetwork(24, 5)
    model.load_state_dict(torch.load(weights_path, map_location='cpu'))
    model.eval()

    dummy_input = torch.randn(1, 24, dtype=torch.float32)
    
    print("[2/3] Exporting to ONNX format:", onnx_path)
    torch.onnx.export(
        model,
        dummy_input,
        onnx_path,
        export_params=True,
        opset_version=14,
        input_names=['lidar_rays_24'],
        output_names=['q_values_5'],
        dynamic_axes={'lidar_rays_24': {0: 'batch_size'}, 'q_values_5': {0: 'batch_size'}},
        # Giu 1 file .onnx duy nhat de chep sang Pi (khong can .onnx.data).
        dynamo=False
    )
    
    # Kiem tra mo hinh ONNX bang onnxruntime
    session = ort.InferenceSession(onnx_path, providers=['CPUExecutionProvider'])
    test_input = np.random.rand(1, 24).astype(np.float32)
    out = session.run(['q_values_5'], {'lidar_rays_24': test_input})
    print(f"-> ONNX Export SUCCESS! Sample Q-values output shape: {out[0].shape}")
    print(f"-> Q-values: {out[0][0]}")

def load_training_history():
    """Doc lich su huan luyen THAT do train_drl.py ghi ra."""
    history_path = os.path.join(BASE_DIR, "training_history.csv")
    if not os.path.exists(history_path):
        return None

    episodes, rewards, steps = [], [], []
    with open(history_path, newline="", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            episodes.append(int(row["episode"]))
            rewards.append(float(row["reward"]))
            steps.append(int(float(row["steps"])))
    if not episodes:
        return None
    return np.array(episodes), np.array(rewards, dtype=np.float64), np.array(steps, dtype=np.float64)


def plot_learning_curve():
    print("[3/3] Generating Learning Curve & Trajectory Evaluation plots...")

    history = load_training_history()
    if history is None:
        # KHONG noi suy / khong sinh nhieu gia. Khong co du lieu that thi khong ve.
        print(
            "-> BO QUA learning curve: khong tim thay training_history.csv.\n"
            "   Hay chay train_drl.py truoc de tao du lieu huan luyen that."
        )
        return False

    episodes, rewards, steps = history
    window = min(20, len(rewards))
    moving_avg = np.convolve(rewards, np.ones(window) / window, mode='valid')
    moving_avg_x = episodes[window - 1:]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    # Subplot 1: Total Reward
    ax1.plot(episodes, rewards, color='royalblue', alpha=0.35,
             label='Episode Reward (du lieu that)')
    ax1.plot(moving_avg_x, moving_avg, color='crimson', linewidth=2.5,
             label=f'Trung binh truot {window} tap')
    ax1.set_ylabel('Diem thuong (Total Reward)', fontsize=11, fontweight='bold')
    ax1.set_title('BIEU DO HOI TU MANG DEEP Q-NETWORK (DQN)', fontsize=13,
                  fontweight='bold', pad=10)
    ax1.grid(True, linestyle='--', alpha=0.6)
    ax1.legend(loc='lower right', frameon=True)

    # Subplot 2: Survival Steps
    ax2.plot(episodes, steps, color='darkorange', alpha=0.35,
             label='So buoc moi tap (du lieu that)')
    steps_avg = np.convolve(steps, np.ones(window) / window, mode='valid')
    ax2.plot(episodes[window - 1:], steps_avg, color='saddlebrown', linewidth=2.5,
             label=f'Trung binh truot {window} tap')
    ax2.set_xlabel('Tap huan luyen (Episode)', fontsize=11, fontweight='bold')
    ax2.set_ylabel('So buoc di chuyen (Steps)', fontsize=11, fontweight='bold')
    ax2.grid(True, linestyle='--', alpha=0.6)
    ax2.legend(loc='lower right', frameon=True)

    plt.tight_layout()
    curve_file = os.path.join(BASE_DIR, "drl_learning_curve.png")
    plt.savefig(curve_file, dpi=300)
    plt.close()
    print(f"-> Saved: {curve_file} (nguon: training_history.csv)")
    return True

def evaluate_and_plot_trajectory():
    print("[EVALUATION] Chay thu nghiem Robot voi Policy AI tren khong gian 2D...")
    onnx_path = os.path.join(BASE_DIR, "amr_policy.onnx")
    session = ort.InferenceSession(onnx_path, providers=['CPUExecutionProvider'])
    input_name = session.get_inputs()[0].name
    output_name = session.get_outputs()[0].name

    env = AMR2DObsAvoidEnv(room_size=6.0, num_lidar_rays=24, max_lidar_dist=3.5)
    state = env.reset()
    
    # Bo tri phong thuc te voi 4 vat can hop ly
    env.obstacles = [
        (2.0, 2.0, 0.35),
        (4.0, 4.0, 0.40),
        (4.5, 1.8, 0.35),
        (1.8, 4.5, 0.35)
    ]
    env.x = 1.0
    env.y = 1.0
    env.theta = 0.50
    state = env._get_lidar_state()

    trajectory_x = [env.x]
    trajectory_y = [env.y]

    for step in range(400):
        # AI suy luan
        inp = state.reshape(1, 24).astype(np.float32)
        q_vals = session.run([output_name], {input_name: inp})[0][0]
        act = int(np.argmax(q_vals))
        
        state, reward, done, _ = env.step(act)
        trajectory_x.append(env.x)
        trajectory_y.append(env.y)
        if done:
            break

    # Ve quy dao 2D
    fig, ax = plt.subplots(figsize=(8, 8))
    # Ve tuong
    room = plt.Rectangle((0, 0), 6.0, 6.0, fill=None, edgecolor='black', linewidth=3, label='Tuong gioi han (Room 6x6m)')
    ax.add_patch(room)

    # Ve chuong ngai vat
    for i, (ox, oy, orad) in enumerate(env.obstacles):
        circle = plt.Circle((ox, oy), orad, color='crimson', alpha=0.7, label='Chuong ngai vat' if i == 0 else "")
        ax.add_patch(circle)
        # Banh an toan
        safe_circle = plt.Circle((ox, oy), orad + 0.15, color='orange', fill=False, linestyle='--', alpha=0.5)
        ax.add_patch(safe_circle)

    # Ve duong di cua Robot
    ax.plot(trajectory_x, trajectory_y, color='deepskyblue', linewidth=2.5, label='Quy dao Robot (AI DRL Nav)')
    ax.plot(trajectory_x[0], trajectory_y[0], 'go', markersize=10, label='Vi tri xuat phat (Start)')
    ax.plot(trajectory_x[-1], trajectory_y[-1], 'ms', markersize=10, label='Vi tri ket thuc (End)')

    # Ve huong cua robot tai mot so diem
    step_jump = max(1, len(trajectory_x) // 12)
    for idx in range(0, len(trajectory_x), step_jump):
        ax.plot(trajectory_x[idx], trajectory_y[idx], 'b.', markersize=6)

    ax.set_xlim(-0.5, 6.5)
    ax.set_ylim(-0.5, 6.5)
    ax.set_aspect('equal')
    ax.set_title('KET QUA DIEU KHIEN NE VAT CAN TU HANH BANG AI DRL (CLO 2 & CLO 3)', fontsize=12, fontweight='bold', pad=12)
    ax.set_xlabel('Toa do X (met)', fontsize=11)
    ax.set_ylabel('Toa do Y (met)', fontsize=11)
    ax.grid(True, linestyle=':', alpha=0.5)
    ax.legend(loc='upper right', frameon=True)

    traj_file = os.path.join(BASE_DIR, "drl_test_trajectory.png")
    plt.tight_layout()
    plt.savefig(traj_file, dpi=300)
    plt.close()
    print(f"-> Saved: {traj_file}")

if __name__ == "__main__":
    export_onnx_and_verify()
    plot_learning_curve()
    evaluate_and_plot_trajectory()
