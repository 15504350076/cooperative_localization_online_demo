#!/usr/bin/env python3
"""分析三盒长包的本机GNSS、UWB和车载IMU；不修改原包。"""

import argparse
import csv
import json
import math
import sqlite3
import struct
from collections import Counter, defaultdict
from datetime import datetime, timezone, timedelta
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from cooperative_interfaces.msg import GnssPosition, UwbRange
from sensor_msgs.msg import Imu
from rclpy.serialization import deserialize_message


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def sql_messages(path, topic):
    db_file = next(path.glob("*.db3"))
    with sqlite3.connect(db_file.resolve().as_uri() + "?mode=ro", uri=True) as db:
        topic_id = db.execute("SELECT id FROM topics WHERE name=?", (topic,)).fetchone()[0]
        yield from db.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY id", (topic_id,))


def write_csv(path, header, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(header)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for box in (201, 202, 203):
        parser.add_argument(f"--box{box}", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    bags = {box: getattr(args, f"box{box}") for box in (201, 202, 203)}
    output = args.output
    output.mkdir(parents=True, exist_ok=True)

    gnss, uwb, imu, imu_gaps, imu_backward = {}, {}, {}, {}, {}
    for box, path in bags.items():
        ident = box - 200
        g = []
        for (raw,) in sql_messages(path / "uwb_gnss", "/gnss/fix"):
            msg = deserialize_message(raw, GnssPosition)
            if msg.node_id == ident:
                g.append((ns(msg.header.stamp), int(msg.status), float(msg.latitude), float(msg.longitude), float(msg.altitude), float(msg.position_covariance[0]), float(msg.position_covariance[4])))
        gnss[box] = np.array(g, dtype=float)
        u = defaultdict(list)
        for (raw,) in sql_messages(path / "uwb_gnss", "/uwb/range"):
            msg = deserialize_message(raw, UwbRange)
            if msg.src_id == ident:
                u[int(msg.target_id)].append((ns(msg.header.stamp), float(msg.distance), int(msg.rolling)))
        uwb[box] = {target: np.array(rows, dtype=float) for target, rows in u.items()}

        # 全量扫描消息头间隔；测量值每20帧抽1帧，得到约50 Hz运动波形。
        samples = []
        large_gaps = []
        previous = None
        backward = 0
        for index, (raw,) in enumerate(sql_messages(path / "imu_camera", "/imu/raw")):
            sec, nano = struct.unpack_from("<iI", raw, 4)
            stamp = sec * 1_000_000_000 + nano
            if previous is not None:
                delta = stamp - previous
                if delta > 100_000_000:
                    large_gaps.append((index, previous, stamp, delta / 1e6))
                if delta < 0:
                    backward += 1
            previous = stamp
            if index % 20:
                continue
            msg = deserialize_message(raw, Imu)
            a, w = msg.linear_acceleration, msg.angular_velocity
            samples.append((ns(msg.header.stamp), a.x, a.y, a.z, w.x, w.y, w.z))
        imu[box] = np.array(samples, dtype=float)
        imu_gaps[box], imu_backward[box] = large_gaps, backward
        print(f"盒{box}: GNSS {len(g)}条，本机UWB {sum(map(len, u.values()))}条，IMU抽样 {len(samples)}条", flush=True)

    # 时间轴严格采用消息Header；所有图的起点均为三盒共同时间范围的开始。
    start = max(max([gnss[b][:, 0].min(), imu[b][:, 0].min()] + [a[:, 0].min() for a in uwb[b].values()]) for b in bags)
    end = min(min([gnss[b][:, 0].max(), imu[b][:, 0].max()] + [a[:, 0].max() for a in uwb[b].values()]) for b in bags)
    start_s, end_s = start / 1e9, end / 1e9
    utc8 = timezone(timedelta(hours=8))
    local_time = lambda t: datetime.fromtimestamp(t, utc8).strftime("%H:%M:%S")

    # 各盒GNSS自己发出的轨迹。坐标转局部东、北，供直观对照，不当作真值。
    all_g = np.concatenate(list(gnss.values()))
    ref_lat, ref_lon = np.nanmedian(all_g[:, 2]), np.nanmedian(all_g[:, 3])
    east_scale = 111_320 * math.cos(math.radians(ref_lat))
    tracks = {}
    for box, g in gnss.items():
        mask = (g[:, 0] >= start) & (g[:, 0] <= end) & (g[:, 1] >= 0) & np.isfinite(g[:, 2:5]).all(axis=1)
        a = g[mask].copy()
        tracks[box] = np.column_stack(((a[:, 0] / 1e9 - start_s) / 60, (a[:, 3] - ref_lon) * east_scale, (a[:, 2] - ref_lat) * 110_540, a[:, 4]))

    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    colors = {201: "#0072B2", 202: "#D55E00", 203: "#009E73"}

    fig, axes = plt.subplots(1, 2, figsize=(13, 5))
    for box, a in tracks.items():
        axes[0].plot(a[:, 1], a[:, 2], label=f"{box}盒", color=colors[box], linewidth=1)
        axes[0].scatter(a[0, 1], a[0, 2], s=32, color=colors[box], marker="o")
        axes[0].scatter(a[-1, 1], a[-1, 2], s=32, color=colors[box], marker="x")
        axes[1].plot(a[:, 0], np.hypot(a[:, 1]-a[0, 1], a[:, 2]-a[0, 2]), label=f"{box}盒", color=colors[box])
    axes[0].set(xlabel="GNSS东向位移（米）", ylabel="GNSS北向位移（米）", title="三盒GNSS轨迹（圆点起点，叉号终点）")
    axes[0].axis("equal")
    axes[1].set(xlabel="自共同记录开始的时间（分钟）", ylabel="与本盒起点的水平距离（米）", title="三盒相对起点的运动范围")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(output / "GNSS轨迹与运动范围.png", dpi=170)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for ax, (a, b) in zip(axes, ((201, 202), (201, 203), (202, 203))):
        for src, target in ((a, b-200), (b, a-200)):
            vals = uwb[src][target]
            mask = (vals[:, 0] >= start) & (vals[:, 0] <= end)
            vals = vals[mask]
            ax.scatter((vals[:, 0]/1e9-start_s)/60, vals[:, 1], s=.5, alpha=.45, label=f"{src}→{target+200}实测")
        ax.set_ylabel("UWB测距（米）")
        ax.set_title(f"{a}盒与{b}盒")
        ax.grid(alpha=.2)
        ax.legend(loc="upper right", markerscale=7)
    axes[-1].set_xlabel("自共同记录开始的时间（分钟）")
    fig.tight_layout()
    fig.savefig(output / "三对盒间UWB测距.png", dpi=170)
    plt.close(fig)

    imu_seconds = {}
    fig, axes = plt.subplots(3, 1, figsize=(13, 8), sharex=True)
    for ax, (box, a) in zip(axes, imu.items()):
        minutes = (a[:, 0] / 1e9 - start_s) / 60
        acc = np.linalg.norm(a[:, 1:4], axis=1)
        gyro = np.linalg.norm(a[:, 4:7], axis=1)
        seconds = np.floor(a[:, 0] / 1e9).astype(np.int64)
        unique, idx = np.unique(seconds, return_inverse=True)
        counts = np.bincount(idx)
        av_acc = np.bincount(idx, weights=acc) / counts
        av_gyro = np.bincount(idx, weights=gyro) / counts
        imu_seconds[box] = np.column_stack((unique, av_acc, av_gyro, counts))
        ax.plot((unique - start_s)/60, av_acc, color=colors[box], linewidth=.8, label="加速度模长")
        ax.set_ylabel(f"{box}盒\n加速度（米/秒²）")
        twin = ax.twinx()
        twin.plot((unique - start_s)/60, av_gyro, color="black", alpha=.45, linewidth=.7, label="角速度模长")
        twin.set_ylabel("角速度（弧度/秒）")
        ax.grid(alpha=.2)
    axes[-1].set_xlabel("自共同记录开始的时间（分钟）")
    fig.tight_layout()
    fig.savefig(output / "车载IMU瞬时运动量.png", dpi=170)
    plt.close(fig)

    # 每10秒的轨迹和距离摘要，用于复查静止/机动及明显跳变。
    summary = {"common_header_start_ns": int(start), "common_header_end_ns": int(end), "common_start_beijing": local_time(start_s), "common_end_beijing": local_time(end_s), "duration_minutes": (end_s-start_s)/60, "boxes": {}}
    for box in bags:
        g, a = gnss[box], imu[box]
        own = {"gnss_count": len(g), "gnss_status": dict(Counter(map(int, g[:, 1]))), "gnss_unique_latitudes": len(np.unique(g[:, 2])), "gnss_unique_longitudes": len(np.unique(g[:, 3])), "gnss_covariance_east_m2_median": float(np.nanmedian(g[:, 5])), "gnss_covariance_north_m2_median": float(np.nanmedian(g[:, 6])), "imu_sample_count": len(a), "imu_backward_count": imu_backward[box], "imu_gap_over_100ms_count": len(imu_gaps[box]), "uwb": {}}
        track = tracks[box]
        own["gnss_track_extent_east_m"] = float(np.ptp(track[:, 1]))
        own["gnss_track_extent_north_m"] = float(np.ptp(track[:, 2]))
        own["gnss_start_end_displacement_m"] = float(np.hypot(*(track[-1, 1:3]-track[0, 1:3])))
        for target, u in uwb[box].items():
            vals = u[(u[:, 0] >= start) & (u[:, 0] <= end)]
            d = vals[:, 1]
            own["uwb"][str(target+200)] = {"count":len(d), "median_m":float(np.median(d)), "p05_m":float(np.quantile(d,.05)), "p95_m":float(np.quantile(d,.95)), "min_m":float(d.min()), "max_m":float(d.max()), "nonpositive":int(np.sum(d<=0)), "max_header_gap_s":float(np.diff(vals[:,0]).max()/1e9), "rolling_nonincrement_count":int(np.sum(np.diff(vals[:,2])<=0))}
        summary["boxes"][str(box)] = own
    (output / "总览统计.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    for box, a in tracks.items():
        write_csv(output / f"盒{box}_GNSS轨迹.csv", ["距共同开始分钟", "东向位置米", "北向位置米", "椭球高米"], a)
    for box, a in imu_seconds.items():
        write_csv(output / f"盒{box}_车载IMU每秒摘要.csv", ["Header整秒", "加速度模长均值米每秒平方", "角速度模长均值弧度每秒", "抽样帧数"], a)
        write_csv(output / f"盒{box}_车载IMU大间隔.csv", ["后一帧序号", "前一帧Header纳秒", "后一帧Header纳秒", "间隔毫秒"], imu_gaps[box])
    for box, links in uwb.items():
        for target, a in links.items():
            write_csv(output / f"盒{box}到{target+200}_UWB.csv", ["Header纳秒", "测距米", "滚动序号"], a)
    print(f"分析目录：{output}")


if __name__ == "__main__":
    main()
