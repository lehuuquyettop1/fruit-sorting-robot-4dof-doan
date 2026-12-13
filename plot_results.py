#!/usr/bin/env python3
"""Script Python đơn giản vẽ 3 biểu đồ kiểm chứng cho Đồ án môn học Robot 4-DOF."""

import csv
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src/fruit_robot_gazebo_v1/scripts"))
import kinematics as kin
import trajectory as traj

OUT = ROOT / "figures"
OUT.mkdir(exist_ok=True)
STAGES_CSV = ROOT / "experiments/live_20261210_103653/stages.csv"


def plot_joint_trajectory():
    """Hình 1: Đồ thị 4 góc khớp q1..q4 theo thời gian (quỹ đạo đa thức bậc 3 + Descartes)."""
    q_home = np.array([np.pi / 2, 1.0, -1.5, -1.07079632679])
    pre_pick = np.array([0.260, -0.100, 0.230])
    pick = np.array([0.260, -0.100, 0.1285])
    pre_drop = np.array([0.0854, 0.3188, 0.250])
    drop = np.array([0.0854, 0.3188, 0.150])

    segments = [
        ("Pre-pick", lambda q: traj.joint_path(q, traj.nearest(kin.top_down(*pre_pick), q), 4.0)),
        ("Descend",  lambda q: traj.vertical_path(q, pick, 3.0)),
        ("Lift",     lambda q: traj.vertical_path(q, pre_pick, 3.0)),
        ("Transfer", lambda q: traj.joint_path(q, traj.nearest(kin.top_down(*pre_drop), q), 4.0)),
        ("Lower",    lambda q: traj.vertical_path(q, drop, 3.0)),
        ("Retreat",  lambda q: traj.vertical_path(q, pre_drop, 3.0)),
        ("Home",     lambda q: traj.joint_path(q, q_home, 4.0)),
    ]

    ts, qs = [], []
    t_offset = 0.0
    q_cur = q_home.copy()
    for _name, fn in segments:
        seg = fn(q_cur)
        for t, q, _v in seg:
            ts.append(t_offset + t)
            qs.append(q)
        t_offset = ts[-1]
        q_cur = qs[-1].copy()

    ts = np.array(ts)
    qs = np.degrees(np.array(qs))

    plt.figure(figsize=(8, 4.5))
    for i in range(4):
        plt.plot(ts, qs[:, i], linewidth=1.8, label=f"Khớp J{i+1}")
    plt.title("Đồ thị góc khớp theo thời gian trong một chu trình gắp–thả quả cam")
    plt.xlabel("Thời gian (s)")
    plt.ylabel("Góc khớp (độ)")
    plt.grid(True, linestyle="--", alpha=0.5)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "fig1_quy_dao_khop.png", dpi=180)
    plt.close()


def plot_tcp_3d():
    """Hình 2: Quỹ đạo 3D của đầu kẹp TCP đo thực tế từ Gazebo (stages.csv)."""
    rows = list(csv.DictReader(STAGES_CSV.open()))
    mango = [r for r in rows if r["fruit"] in ("", "mango")]
    xs = [float(r["tcp_x_m"]) * 1000 for r in mango]
    ys = [float(r["tcp_y_m"]) * 1000 for r in mango]
    zs = [float(r["tcp_z_m"]) * 1000 for r in mango]
    labels = [r["stage"] for r in mango]

    fig = plt.figure(figsize=(7.5, 5.5))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(xs, ys, zs, "-o", color="tab:blue", linewidth=1.8, markersize=5, label="Đường đi TCP (đo thực tế)")
    for x, y, z, lbl in zip(xs, ys, zs, labels):
        if lbl in ("initial_home", "pre_pick", "descend", "transfer", "lower"):
            ax.text(x, y, z + 10, lbl, fontsize=8)
    ax.set_title("Quỹ đạo 3D của đầu kẹp TCP đo từ Gazebo (chu trình quả xoài)")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")
    ax.legend()
    plt.tight_layout()
    plt.savefig(OUT / "fig2_quy_dao_tcp_3d.png", dpi=180)
    plt.close()


def plot_stage_errors():
    """Hình 3: Biểu đồ sai số góc khớp cực đại tại các pha chuyển động (stages.csv)."""
    rows = [r for r in csv.DictReader(STAGES_CSV.open()) if r["fruit"] == "mango" and r["joint_max_error_rad"]]
    names = [r["stage"] for r in rows]
    errs = [float(r["joint_max_error_rad"]) for r in rows]

    plt.figure(figsize=(8, 4.2))
    plt.bar(names, errs, color="steelblue", edgecolor="black", width=0.55)
    plt.axhline(0.008, color="red", linestyle="--", linewidth=1.5, label="Ngưỡng cho phép (0,008 rad)")
    plt.title("Sai số góc khớp cực đại tại điểm cuối mỗi pha (đo thực tế trên Gazebo)")
    plt.xlabel("Pha chuyển động")
    plt.ylabel("Sai số góc khớp cực đại (rad)")
    plt.xticks(rotation=25)
    plt.grid(axis="y", linestyle="--", alpha=0.5)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "fig3_sai_so_khop_theo_pha.png", dpi=180)
    plt.close()


if __name__ == "__main__":
    plot_joint_trajectory()
    plot_tcp_3d()
    plot_stage_errors()
    print("Đã xuất 3 hình vào:", OUT)
