#!/usr/bin/env python3
"""Compare a FAST-LIVO2 trajectory with ground truth (ATE after SE(3) alignment) and plot it.

Input trajectory:
  - a ROS 2 bag recorded with `ros2 bag record /aft_mapped_to_init`  (needs `pip install rosbags`)
  - or a TUM file: "t x y z qx qy qz qw"
Ground truth: TUM file (Newer College: ground_truth/tum_format/gt_*.csv)

The odometry message must carry sensor time (this fork stamps /aft_mapped_to_init with the
LiDAR/camera time, so playback speed / processing delay do not matter).

Example:
  python3 scripts/evaluate_trajectory.py Log/odom_math_hard \
      "data/nc2021_calib/.../ground_truth/tum_format/gt_math_hard.csv" \
      --title 'Newer College 2021 - math-hard' -o docs/images/trajectory_math_hard.png
"""
import argparse
import os
import sys

import numpy as np


def load_bag(path, topic):
    try:
        from pathlib import Path
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore
    except ImportError:
        sys.exit("Reading a bag needs the 'rosbags' package:  pip install rosbags")
    rows = []
    with AnyReader([Path(path)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            sys.exit(f"Topic {topic} not found in {path}")
        for conn, _, raw in reader.messages(connections=conns):
            m = reader.deserialize(raw, conn.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                         p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    a = np.array(rows)
    a = a[np.argsort(a[:, 0])]
    return a[np.r_[True, np.diff(a[:, 0]) > 1e-6]]   # drop duplicate stamps


def load_tum(path):
    return np.loadtxt(path, comments="#", delimiter=None)[:, :8]


def umeyama_se3(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((dst - md).T @ (src - ms) / len(src))
    E = np.eye(3)
    E[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ E @ Vt
    return R, md - R @ ms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("traj", help="ROS 2 bag directory or TUM file of the estimate")
    ap.add_argument("gt", help="ground truth TUM file")
    ap.add_argument("--topic", default="/aft_mapped_to_init")
    ap.add_argument("--max-dt", type=float, default=0.05, help="max |t_est - t_gt| for association (s)")
    ap.add_argument("--title", default="FAST-LIVO2 vs ground truth")
    ap.add_argument("--label", default="FAST-LIVO2")
    ap.add_argument("-o", "--out", default="trajectory.png", help="output figure")
    ap.add_argument("--save-tum", help="also write the estimate as a TUM file")
    args = ap.parse_args()

    est = load_bag(args.traj, args.topic) if os.path.isdir(args.traj) else load_tum(args.traj)
    gt = load_tum(args.gt)
    if est[0, 0] > gt[-1, 0] or est[-1, 0] < gt[0, 0]:
        sys.exit("Estimate and ground truth do not overlap in time. Was the odometry stamped with "
                 "wall-clock time (old build)? Rebuild this fork and record again.")
    if args.save_tum:
        np.savetxt(args.save_tum, est, fmt="%.6f")

    # associate each estimate with the ground truth (linear interpolation of position)
    i = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
    dt = np.minimum(np.abs(gt[i, 0] - est[:, 0]), np.abs(gt[i - 1, 0] - est[:, 0]))
    m = (dt < args.max_dt) & (est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])
    t = est[m, 0]
    g = np.stack([np.interp(t, gt[:, 0], gt[:, k]) for k in (1, 2, 3)], axis=1)
    R, tr = umeyama_se3(est[m, 1:4], g)
    e_al = (R @ est[m, 1:4].T).T + tr
    err = np.linalg.norm(e_al - g, axis=1)
    rmse = float(np.sqrt(np.mean(err ** 2)))
    length = float(np.sum(np.linalg.norm(np.diff(g, axis=0), axis=1)))

    print(f"poses matched : {m.sum()} / {len(est)}")
    print(f"duration      : {t[-1] - t[0]:.1f} s, length {length:.1f} m")
    print(f"ATE RMSE      : {rmse:.3f} m")
    print(f"ATE mean/med  : {err.mean():.3f} / {np.median(err):.3f} m, max {err.max():.3f} m")
    print(f"drift (RMSE/length): {100 * rmse / max(length, 1e-6):.2f} %")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(13, 5.2), gridspec_kw={"width_ratios": [1.15, 1]})
    ax[0].plot(g[:, 0], g[:, 1], "k--", lw=1.6, label="Ground truth")
    ax[0].plot(e_al[:, 0], e_al[:, 1], color="#d62728", lw=1.4, label=args.label)
    ax[0].plot(*g[0, :2], "go", ms=8, label="start")
    ax[0].set_aspect("equal")
    ax[0].grid(alpha=0.3)
    ax[0].set_xlabel("x [m]")
    ax[0].set_ylabel("y [m]")
    ax[0].legend(fontsize=9)
    ax[0].set_title("Trajectory (top view, SE(3)-aligned)")
    ax[1].plot(t - t[0], err * 100, color="#1f77b4", lw=1.2)
    ax[1].axhline(rmse * 100, color="#d62728", ls="--", lw=1, label=f"RMSE = {rmse * 100:.1f} cm")
    ax[1].set_xlabel("time [s]")
    ax[1].set_ylabel("position error [cm]")
    ax[1].grid(alpha=0.3)
    ax[1].legend()
    ax[1].set_title("Absolute trajectory error")
    fig.suptitle(f"{args.title}  ({length:.0f} m, {t[-1] - t[0]:.0f} s)", fontsize=12)
    fig.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    fig.savefig(args.out, dpi=130)
    print(f"figure        : {args.out}")


if __name__ == "__main__":
    main()
