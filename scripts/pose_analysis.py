#!/usr/bin/env python3
"""Analisis pose dan lintasan Soal 5 dari rosbag misi patroli."""
import argparse
import json
import math
import os
import yaml
import numpy as np
import rosbag
from PIL import Image
from tf.transformations import euler_from_quaternion

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def quat_to_yaw_manual(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(rad):
    return math.atan2(math.sin(rad), math.cos(rad))


def load_map(map_yaml_path):
    with open(map_yaml_path, "r", encoding="utf-8") as fh:
        meta = yaml.safe_load(fh)
    img_path = meta["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(map_yaml_path), img_path)
    img = np.array(Image.open(img_path))
    resolution = float(meta["resolution"])
    origin_x, origin_y = float(meta["origin"][0]), float(meta["origin"][1])
    height, width = img.shape[:2]
    extent = [
        origin_x,
        origin_x + width * resolution,
        origin_y,
        origin_y + height * resolution,
    ]
    return img, extent, meta


def read_bag_poses(bag_path):
    odom_list = []
    amcl_list = []
    t0 = None

    with rosbag.Bag(bag_path, "r") as bag:
        for topic, msg, t in bag.read_messages(topics=["/odom", "/amcl_pose"]):
            ts = t.to_sec()
            if t0 is None:
                t0 = ts
            rel_t = ts - t0
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw_manual = quat_to_yaw_manual(q.x, q.y, q.z, q.w)
            _, _, yaw_tf = euler_from_quaternion([q.x, q.y, q.z, q.w])
            rec = {
                "t": rel_t,
                "x": float(p.x),
                "y": float(p.y),
                "qx": float(q.x),
                "qy": float(q.y),
                "qz": float(q.z),
                "qw": float(q.w),
                "yaw_manual": float(yaw_manual),
                "yaw_tf": float(yaw_tf),
            }
            if topic == "/odom":
                odom_list.append(rec)
            else:
                amcl_list.append(rec)
    return odom_list, amcl_list


def find_nearest(records, target_t):
    best = None
    best_dt = float("inf")
    for rec in records:
        dt = abs(rec["t"] - target_t)
        if dt < best_dt:
            best_dt = dt
            best = rec
    return best, best_dt


def main():
    parser = argparse.ArgumentParser(description="Analisis pose /odom vs /amcl_pose (Soal 5).")
    parser.add_argument("--bag", required=True, help="Path ke mission.bag")
    parser.add_argument("--map", required=True, help="Path ke maps/map.yaml")
    parser.add_argument("--patrol", default="", help="Opsional path ke config/patrol_points.yaml")
    parser.add_argument("--out-dir", required=True, help="Folder output plot dan JSON")
    parser.add_argument("--samples", type=int, default=5, help="Jumlah sampel perbandingan quaternion")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    map_img, extent, _ = load_map(args.map)
    odom_data, amcl_data = read_bag_poses(args.bag)

    if not odom_data or not amcl_data:
        raise RuntimeError(
            f"Data tidak lengkap di bag: odom={len(odom_data)}, amcl_pose={len(amcl_data)}"
        )

    patrol_cfg = None
    if args.patrol and os.path.exists(args.patrol):
        with open(args.patrol, "r", encoding="utf-8") as fh:
            patrol_cfg = yaml.safe_load(fh)

    # Sample evenly across the mission after initial movement begins.
    n = len(odom_data)
    sample_fractions = np.linspace(0.10, 0.90, max(3, args.samples))
    sample_rows = []
    for frac in sample_fractions:
        idx = int(frac * (n - 1))
        od = odom_data[idx]
        am, dt = find_nearest(amcl_data, od["t"])
        diff_tf = abs(normalize_angle(od["yaw_manual"] - od["yaw_tf"]))
        pos_err = math.hypot(od["x"] - am["x"], od["y"] - am["y"])
        yaw_err = abs(normalize_angle(od["yaw_manual"] - am["yaw_tf"]))
        sample_rows.append(
            {
                "time_s": round(od["t"], 2),
                "qx": round(od["qx"], 6),
                "qy": round(od["qy"], 6),
                "qz": round(od["qz"], 6),
                "qw": round(od["qw"], 6),
                "yaw_manual_rad": round(od["yaw_manual"], 6),
                "yaw_tf_rad": round(od["yaw_tf"], 6),
                "diff_manual_tf_rad": float(f"{diff_tf:.2e}"),
                "odom_x": round(od["x"], 4),
                "odom_y": round(od["y"], 4),
                "amcl_x": round(am["x"], 4),
                "amcl_y": round(am["y"], 4),
                "amcl_yaw_rad": round(am["yaw_tf"], 6),
                "pos_diff_odom_amcl_m": round(pos_err, 4),
                "yaw_diff_odom_amcl_rad": round(yaw_err, 4),
                "amcl_dt_s": round(dt, 3),
            }
        )

    # Compute drift metrics across all AMCL timestamps.
    pos_diffs = []
    yaw_diffs = []
    for am in amcl_data:
        od, _ = find_nearest(odom_data, am["t"])
        pos_diffs.append(math.hypot(od["x"] - am["x"], od["y"] - am["y"]))
        yaw_diffs.append(abs(normalize_angle(od["yaw_tf"] - am["yaw_tf"])))

    stats = {
        "odom_messages": len(odom_data),
        "amcl_messages": len(amcl_data),
        "duration_sec": round(odom_data[-1]["t"], 2),
        "mean_pos_diff_m": round(float(np.mean(pos_diffs)), 4),
        "max_pos_diff_m": round(float(np.max(pos_diffs)), 4),
        "final_pos_diff_m": round(float(pos_diffs[-1]), 4),
        "mean_yaw_diff_rad": round(float(np.mean(yaw_diffs)), 4),
        "max_yaw_diff_rad": round(float(np.max(yaw_diffs)), 4),
        "final_yaw_diff_rad": round(float(yaw_diffs[-1]), 4),
        "samples": sample_rows,
    }

    stats_path = os.path.join(args.out_dir, "pose_analysis_results.json")
    with open(stats_path, "w", encoding="utf-8") as fh:
        json.dump(stats, fh, indent=2)

    # Crop tightly around the explored house map region for clean readability.
    occupied_mask = map_img < 200
    ys_occ, xs_occ = np.where(occupied_mask)
    res = (extent[1] - extent[0]) / map_img.shape[1]
    if len(xs_occ) > 0:
        x_min_m = extent[0] + max(0, xs_occ.min() - 20) * res
        x_max_m = extent[0] + min(map_img.shape[1], xs_occ.max() + 20) * res
        # Image row 0 corresponds to extent[3] (top) in matplotlib imshow default origin='upper'.
        y_max_m = extent[3] - max(0, ys_occ.min() - 20) * res
        y_min_m = extent[3] - min(map_img.shape[0], ys_occ.max() + 20) * res
    else:
        x_min_m, x_max_m, y_min_m, y_max_m = extent

    odom_x = np.array([r["x"] for r in odom_data])
    odom_y = np.array([r["y"] for r in odom_data])
    odom_yaw = np.array([r["yaw_tf"] for r in odom_data])

    amcl_x = np.array([r["x"] for r in amcl_data])
    amcl_y = np.array([r["y"] for r in amcl_data])
    amcl_yaw = np.array([r["yaw_tf"] for r in amcl_data])

    fig, ax = plt.subplots(figsize=(10.5, 7.5), dpi=300)
    ax.imshow(map_img, cmap="gray", extent=extent, origin="upper", alpha=0.88)

    ax.plot(odom_x, odom_y, color="#d95f02", linewidth=1.8, linestyle="--", label="Lintasan /odom (Odometri)", zorder=3)
    ax.plot(amcl_x, amcl_y, color="#1b7837", linewidth=2.2, label="Lintasan /amcl_pose (AMCL)", zorder=4)

    # Subsample heading arrows by distance so arrows stay readable without clutter.
    def select_arrow_indices(xs, ys, step_m=0.85):
        selected = [0]
        acc = 0.0
        for i in range(1, len(xs)):
            acc += math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
            if acc >= step_m:
                selected.append(i)
                acc = 0.0
        if selected[-1] != len(xs) - 1:
            selected.append(len(xs) - 1)
        return selected

    od_idx = select_arrow_indices(odom_x, odom_y, step_m=0.95)
    am_idx = select_arrow_indices(amcl_x, amcl_y, step_m=0.95)

    ax.quiver(
        odom_x[od_idx],
        odom_y[od_idx],
        np.cos(odom_yaw[od_idx]),
        np.sin(odom_yaw[od_idx]),
        color="#d95f02",
        angles="xy",
        scale_units="xy",
        scale=2.2,
        width=0.0032,
        headwidth=4.0,
        alpha=0.85,
        zorder=5,
        label="Arah yaw /odom",
    )
    ax.quiver(
        amcl_x[am_idx],
        amcl_y[am_idx],
        np.cos(amcl_yaw[am_idx]),
        np.sin(amcl_yaw[am_idx]),
        color="#1b7837",
        angles="xy",
        scale_units="xy",
        scale=2.2,
        width=0.0036,
        headwidth=4.2,
        zorder=6,
        label="Arah yaw /amcl_pose",
    )

    if patrol_cfg:
        home = patrol_cfg.get("home_point")
        if home:
            ax.scatter(
                home["x"],
                home["y"],
                marker="*",
                s=190,
                color="#7570b3",
                edgecolor="black",
                linewidth=0.8,
                zorder=8,
                label="Titik Awal / Home",
            )
            ax.annotate(
                "Start/Home",
                (home["x"], home["y"]),
                textcoords="offset points",
                xytext=(-44, -22),
                fontsize=8.5,
                fontweight="bold",
                color="#3f2d75",
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#7570b3", alpha=0.92),
            )
        for i, wp in enumerate(patrol_cfg.get("patrol_points", []), start=1):
            ax.scatter(
                wp["x"],
                wp["y"],
                marker="o",
                s=75,
                color="#1f78b4",
                edgecolor="white",
                linewidth=1.0,
                zorder=7,
                label="Titik Patroli" if i == 1 else None,
            )
            ax.annotate(
                f"WP{i}",
                (wp["x"], wp["y"]),
                textcoords="offset points",
                xytext=(6, 6),
                fontsize=8.5,
                fontweight="bold",
                color="#0b3c5d",
                bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="#1f78b4", alpha=0.85),
            )

    ax.set_xlim(x_min_m, x_max_m)
    ax.set_ylim(y_min_m, y_max_m)
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", linewidth=0.6, alpha=0.6)
    ax.set_xlabel("X pada frame map (meter)", fontsize=10)
    ax.set_ylabel("Y pada frame map (meter)", fontsize=10)
    ax.set_title(
        "Perbandingan Lintasan dan Arah Orientasi (/odom vs /amcl_pose) di Atas Peta turtlebot3_house",
        fontsize=11.5,
        fontweight="bold",
        pad=10,
    )
    ax.legend(loc="lower right", fontsize=8.5, framealpha=0.92)
    plt.tight_layout()

    plot_path = os.path.join(args.out_dir, "trajectory_odom_vs_amcl.png")
    plt.savefig(plot_path, dpi=300)
    plt.close(fig)

    print("=== RINGKASAN ANALISIS POSE (SOAL 5) ===")
    print(f"Durasi misi: {stats['duration_sec']} s | /odom: {stats['odom_messages']} | /amcl_pose: {stats['amcl_messages']}")
    print(
        f"Deviasi posisi /odom vs /amcl_pose -> rata-rata: {stats['mean_pos_diff_m']} m, "
        f"maks: {stats['max_pos_diff_m']} m, akhir: {stats['final_pos_diff_m']} m"
    )
    print(
        f"Deviasi yaw /odom vs /amcl_pose    -> rata-rata: {stats['mean_yaw_diff_rad']} rad, "
        f"maks: {stats['max_yaw_diff_rad']} rad, akhir: {stats['final_yaw_diff_rad']} rad"
    )
    print("\nSampel Konversi Quaternion -> Yaw:")
    for row in sample_rows:
        print(
            f"  t={row['time_s']:6.2f}s | qz={row['qz']:+.5f}, qw={row['qw']:+.5f} | "
            f"manual={row['yaw_manual_rad']:+.5f} rad | tf={row['yaw_tf_rad']:+.5f} rad | "
            f"selisih={row['diff_manual_tf_rad']:.2e} | amcl_yaw={row['amcl_yaw_rad']:+.5f} rad | "
            f"pos_err={row['pos_diff_odom_amcl_m']:.4f} m"
        )
    print(f"\nPlot disimpan: {plot_path}")
    print(f"JSON disimpan: {stats_path}")


if __name__ == "__main__":
    main()
