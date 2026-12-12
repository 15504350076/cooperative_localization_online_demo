#!/usr/bin/env python3
"""实测IMU静止标定和短时纯惯性积分；原始包只读。"""

import csv
import json
import math
import sqlite3
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from evaluate_rte import read_ros_bag

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "data/inertial_review_20261212"
BIN = np.dtype([("t", "<u8"), ("received", "<u8"), ("gyro", "<f8", 3), ("accel", "<f8", 3)])
G = 9.80665


def trajectory(folder, box, start_ns=None):
    if start_ns is None:
        a = np.genfromtxt(folder / f"gnss_{box}_enu.csv", delimiter=",", names=True, encoding="utf-8-sig")
        return a["header_ns"] / 1e9, np.column_stack((a["east_m"], a["north_m"], a["up_m"]))
    a = np.genfromtxt(folder / f"盒{box}_GNSS轨迹.csv", delimiter=",", names=True, encoding="utf-8-sig")
    return start_ns / 1e9 + a["距共同开始分钟"] * 60, np.column_stack(
        (a["东向位置米"], a["北向位置米"], a["椭球高米"]))


def binary_imu(folder, box, lo, hi):
    a = np.memmap(folder / f"inputs/imu_{box}_raw_flu.bin", dtype=BIN, mode="r")
    first, last = np.searchsorted(a["t"], [int(lo * 1e9), int(hi * 1e9)])
    a = a[first:last:10]  # 原始约1000 Hz，取约100 Hz作短时解算。
    return a["t"].astype(np.float64) / 1e9, np.asarray(a["gyro"]), np.asarray(a["accel"])


def december10_imu(box, lo, hi):
    path = ROOT / "data/analysis_20261210/rte_imu_uwb_input.csv"
    rows = []
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            if row["kind"] != "I" or int(row["node_id"]) != box - 200:
                continue
            t = int(row["timestamp_ns"]) / 1e9
            if lo <= t <= hi:
                rows.append([t, *(float(row[f"v{i}"]) for i in range(6))])
    a = np.asarray(rows)
    return a[:, 0], a[:, 1:4], a[:, 4:7]


def december4_imu(box, lo, hi):
    bag = ROOT / f"data/field_support_20261204/三盒工作副本_20261204/原始包副本/box{box}/imu_camera"
    rows = []
    for index, (stamp, _, value) in enumerate(read_ros_bag(bag, "/imu/raw")):
        t = stamp / 1e9
        if t > hi:
            break
        if t >= lo and index % 10 == 0:
            gx, gy, gz, ax, ay, az = value
            rows.append((t, gx, -gy, -gz, ax, -ay, -az))
    a = np.asarray(rows)
    return a[:, 0], a[:, 1:4], a[:, 4:7]


def static_init(t, gyro, accel, begin, end):
    mask = (t >= begin) & (t < end)
    if mask.sum() < 100:
        raise ValueError("静止标定样本不足")
    w = np.mean(gyro[mask], axis=0)
    a = np.mean(accel[mask], axis=0)
    roll = math.atan2(a[1], a[2])
    pitch = math.atan2(-a[0], math.hypot(a[1], a[2]))
    return w, a, roll, pitch


def integrate(t, gyro, accel, start, seconds, bias, roll, pitch, yaw, position, velocity, max_dt=.05):
    mask = (t >= start) & (t <= start + seconds)
    t, gyro, accel = t[mask], gyro[mask], accel[mask]
    q = Rotation.from_euler("ZYX", [yaw, pitch, roll])
    p = np.array(position, dtype=float)
    v = np.array(velocity, dtype=float)
    times, positions = [t[0]], [p.copy()]
    gaps = 0
    last_t = t[0]
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if not 0 < dt <= max_dt:
            gaps += 1
            break  # 间断处结束，不把不明运动当零运动补上。
        q = q * Rotation.from_rotvec((gyro[i - 1] - bias) * dt)
        a_nav = q.apply(accel[i - 1]) - [0, 0, G]
        p += v * dt + .5 * a_nav * dt * dt
        v += a_nav * dt
        last_t = t[i]
        if t[i] - times[-1] >= .95:
            times.append(t[i])
            positions.append(p.copy())
    if last_t > times[-1]:
        times.append(last_t)
        positions.append(p.copy())
    return np.asarray(times), np.asarray(positions), gaps


def moving_case(name, folder, phase_start, imu_reader, gnss_start=None):
    rows = []
    fig, axes = plt.subplots(1, 3, figsize=(14, 3.8), sharey=True)
    track_fig, track_axes = (plt.subplots(1, 3, figsize=(14, 4)) if name == "12月10日" else (None, None))
    for ax, box in zip(axes, (201, 202, 203)):
        gt, gp = trajectory(folder, box, gnss_start)
        t, w, a = imu_reader(box, gt[0] + 20, phase_start + 1020)
        bias, mean_a, roll, pitch = static_init(t, w, a, gt[0] + 30, gt[0] + 90)
        # 运动阶段选第一个有稳定行进方向的时刻。GNSS仅定初值，不在积分中修正。
        grid = np.arange(phase_start + 5, phase_start + 900)
        e1 = np.interp(grid + 5, gt, gp[:, 0]) - np.interp(grid - 5, gt, gp[:, 0])
        n1 = np.interp(grid + 5, gt, gp[:, 1]) - np.interp(grid - 5, gt, gp[:, 1])
        moving = np.flatnonzero(np.hypot(e1, n1) / 10 >= .7)
        if len(moving) == 0:
            rows.append({"轮次": name, "盒号": box, "状态": "机动段未找到可用行进方向"})
            continue
        start = float(grid[moving[0]])
        ve = np.interp(start + 5, gt, gp[:, 0]) - np.interp(start - 5, gt, gp[:, 0])
        vn = np.interp(start + 5, gt, gp[:, 1]) - np.interp(start - 5, gt, gp[:, 1])
        velocity = [ve / 10, vn / 10, 0]
        yaw = math.atan2(vn, ve)
        p0 = np.array([np.interp(start, gt, gp[:, k]) for k in range(3)])
        tt, pp, gaps = integrate(t, w, a, start, 120, bias, roll, pitch, yaw, p0, velocity)
        reference = np.column_stack([np.interp(tt, gt, gp[:, k]) for k in range(3)])
        err = np.linalg.norm(pp[:, :2] - reference[:, :2], axis=1)
        at = lambda sec: float(np.interp(sec, tt - start, err)) if tt[-1] - start >= sec - .05 else None
        ax.plot((tt - start), err, lw=1, label="纯IMU积分与GNSS位置差")
        ax.set(title=f"{box}盒", xlabel="开始积分后时间（秒）")
        ax.grid(alpha=.25)
        if track_axes is not None:
            track_ax = track_axes[box - 201]
            track_ax.plot(reference[:, 0] - p0[0], reference[:, 1] - p0[1], label="GNSS轨迹")
            track_ax.plot(pp[:, 0] - p0[0], pp[:, 1] - p0[1], label="纯IMU积分")
            track_ax.set(title=f"{box}盒", xlabel="相对起点东向位置（米）", ylabel="相对起点北向位置（米）")
            track_ax.set_aspect("equal", adjustable="datalim")
            track_ax.grid(alpha=.25)
            track_ax.legend(loc="upper right")
        rows.append({"轮次": name, "盒号": box, "状态": "遇到IMU时间间断" if gaps else "完成120秒", "标定起点秒": float(gt[0] + 30),
                     "积分起点秒": start, "积分时长秒": float(tt[-1] - start),
                     "静止陀螺零偏弧度每秒": bias.tolist(),
                     "静止比力均值米每秒平方": mean_a.tolist(),
                     "初始横滚俯仰航向度": np.degrees([roll, pitch, yaw]).tolist(),
                     "GNSS初始速度米每秒": velocity, "中断计数": gaps,
                     "10秒位置差米": at(10), "30秒位置差米": at(30),
                     "60秒位置差米": at(60), "120秒位置差米": at(120)})
    axes[0].set_ylabel("水平位置差（米）")
    fig.suptitle(f"{name}：静止估偏、GNSS给初值后的纯IMU积分")
    fig.tight_layout()
    fig.savefig(OUT / f"{name}_惯性积分前两分钟.png", dpi=170)
    plt.close(fig)
    if track_fig is not None:
        track_fig.suptitle("12月10日：GNSS给定初值后的短时轨迹对照")
        track_fig.tight_layout()
        track_fig.savefig(OUT / "12月10日_短时惯性轨迹与GNSS对照.png", dpi=170)
        plt.close(track_fig)
    return rows


def static_december11():
    source = ROOT / "data/field_20261211/extracted"
    rows = []
    for box in (201, 202, 203):
        folders = sorted((source / str(box)).glob(f"preflight_box{box}_20261211_*"))
        folders = [p for p in folders if json.loads((p / "检查结果.json").read_text())["duration_s"] >= 700]
        for group, folder in enumerate(folders, 1):
            path = (folder / "imu_camera/imu_camera_0.db3").resolve()
            t, w, a = [], [], []
            with sqlite3.connect(path.as_uri() + "?mode=ro", uri=True) as db:
                for (raw,) in db.execute("SELECT data FROM messages WHERE id % 100 = 0 ORDER BY id"):
                    msg = deserialize_message(raw, Imu)
                    t.append(msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)
                    w.append([msg.angular_velocity.x, -msg.angular_velocity.y, -msg.angular_velocity.z])
                    a.append([msg.linear_acceleration.x, -msg.linear_acceleration.y, -msg.linear_acceleration.z])
            t, w, a = np.asarray(t), np.asarray(w), np.asarray(a)
            bias, mean_a, roll, pitch = static_init(t, w, a, t[0] + 10, t[0] + 70)
            # 第3组202在约第4.3分钟移动，八组统一只比较移动前的两分钟。
            span = 120
            tt, pp, gaps = integrate(t, w, a, t[0] + 70, span, bias, roll, pitch, 0,
                                     [0, 0, 0], [0, 0, 0], max_dt=.2)
            rows.append({"组别": group, "盒号": box, "静止段长度秒": span,
                         "原始抽样条数": len(t), "标定陀螺零偏z弧度每秒": bias[2],
                         "加速度模长偏离标准重力米每秒平方": np.linalg.norm(mean_a) - G,
                         "陀螺z标准差弧度每秒": float(np.std(w[(t >= t[0] + 10) & (t < t[0] + 70), 2])),
                         "自由积分末端水平位移米": float(np.linalg.norm(pp[-1, :2])),
                         "实际积分秒": float(tt[-1] - tt[0]), "中断计数": gaps})
    x = np.arange(1, 9)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for box in (201, 202, 203):
        q = [r for r in rows if r["盒号"] == box]
        axes[0].plot(x, np.array([r["标定陀螺零偏z弧度每秒"] for r in q]) * 180 / math.pi * 3600,
                     "o-", label=f"{box}盒")
        axes[1].plot(x, [r["自由积分末端水平位移米"] for r in q], "o-", label=f"{box}盒")
    axes[0].set(ylabel="静止段z轴陀螺平均值（度/小时）", xlabel="12月11日采集组别", xticks=x)
    axes[1].set(ylabel="自由积分约两分钟末端水平位移（米）", xlabel="12月11日采集组别", xticks=x)
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT / "12月11日八组IMU零位与静止积分.png", dpi=170)
    plt.close(fig)
    return rows


def static_december2():
    source = ROOT / "data/field_support_20261202/static_10min_three_groups/第1组"
    fig, ax = plt.subplots(figsize=(8, 4))
    rows = []
    for box in (201, 202, 203):
        bag = source / f"盒{box}/data/imu_camera"
        samples = []
        first = None
        for index, (stamp, _, value) in enumerate(read_ros_bag(bag, "/imu/raw")):
            t = stamp / 1e9
            if first is None:
                first = t
            if t > first + 195:
                break
            if index % 10 == 0:
                gx, gy, gz, ax0, ay, az = value
                samples.append((t, gx, -gy, -gz, ax0, -ay, -az))
        sample = np.asarray(samples)
        t, w, a = sample[:, 0], sample[:, 1:4], sample[:, 4:7]
        bias, mean_a, roll, pitch = static_init(t, w, a, first + 10, first + 70)
        tt, pp, gaps = integrate(t, w, a, first + 70, 120, bias, roll, pitch,
                                 0, [0, 0, 0], [0, 0, 0])
        drift = np.linalg.norm(pp[:, :2], axis=1)
        ax.plot(tt - tt[0], drift, label=f"{box}盒")
        rows.append({"盒号": box, "静止陀螺零偏z度每小时": float(bias[2] * 180 / math.pi * 3600),
                     "加速度模长偏离标准重力米每秒平方": float(np.linalg.norm(mean_a) - G),
                     "实际积分秒": float(tt[-1] - tt[0]),
                     "末端水平位移米": float(drift[-1]), "中断计数": gaps})
    ax.set(xlabel="开始自由积分后时间（秒）", ylabel="纯IMU推算的水平位移（米）",
           title="12月2日第一组：静止数据的纯惯性积分")
    ax.grid(alpha=.25)
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(OUT / "12月2日静止惯性积分.png", dpi=170)
    plt.close(fig)
    with (OUT / "12月2日静止IMU试算.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    return rows


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=font).get_name(),
                         "axes.unicode_minus": False})
    cases = [("12月5日", ROOT / "data/offline_checks/new_three_boxes_20261205_review")]
    cases += [(f"12月9日{letter}轮", ROOT / f"data/offline_checks/new_three_boxes_20261209_review/{folder}")
              for letter, folder in (("A", "A_1051"), ("B", "B_1439"), ("C", "C_1612"))]
    results = []
    dec4 = ROOT / "data/field_support_20261204/三盒工作副本_20261204/分析结果"
    dec4_start = json.loads((dec4 / "总览统计.json").read_text())["common_header_start_ns"]
    results.extend(moving_case("12月4日", dec4, 1796371320.0, december4_imu, dec4_start))
    for name, folder in cases:
        phase = json.loads((folder / "phase_summary.json").read_text())["phases"][1]["start_ns"] / 1e9
        results.extend(moving_case(name, folder, phase,
                                   lambda box, lo, hi: binary_imu(folder, box, lo, hi)))
    summary = json.loads((ROOT / "data/analysis_20261210/总览统计.json").read_text())
    start_ns = summary["common_header_start_ns"]
    motion = 1796887878.0  # 本轮现场阶段边界，北京时间15:31:18。
    results.extend(moving_case("12月10日", ROOT / "data/analysis_20261210", motion,
                               december10_imu, start_ns))
    static_december2()
    static = static_december11()
    (OUT / "机动短时惯性积分.json").write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n")
    with (OUT / "12月11日八组静止IMU统计.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=static[0].keys())
        writer.writeheader()
        writer.writerows(static)
    print(json.dumps(results, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    main()
