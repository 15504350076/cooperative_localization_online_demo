#!/usr/bin/env python3
"""只读分析 2026-12-11 三盒八组 GNSS/UWB/车载 IMU 静止包。"""

import csv
import json
import math
import sqlite3
from datetime import datetime, timedelta, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from cooperative_interfaces.msg import GnssPosition, UwbRange
from matplotlib import font_manager
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "data/field_20261211/extracted"
OUT = ROOT / "data/analysis_20261211"
TZ = timezone(timedelta(hours=8))


def read_topic(folder, bag, topic):
    path = folder / bag / f"{bag}_0.db3"
    with sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True) as db:
        topic_id = db.execute("SELECT id FROM topics WHERE name=?", (topic,)).fetchone()[0]
        yield from db.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY id", (topic_id,))


def main():
    OUT.mkdir(exist_ok=True)
    folders = {}
    for box in (201, 202, 203):
        paths = sorted((SOURCE / str(box)).glob(f"preflight_box{box}_20261211_*"))
        folders[box] = [p for p in paths if json.loads((p / "检查结果.json").read_text())["duration_s"] >= 700]
        assert len(folders[box]) == 8, (box, len(folders[box]))

    summaries, edges, gnss_rows, imu_rows = [], [], [], []
    all_uwb = {}
    all_gnss = {}
    moved_gnss = None
    moved_imu = None
    for group in range(8):
        group_gnss, group_uwb = {}, {}
        limits = []
        for box in (201, 202, 203):
            folder = folders[box][group]
            meta = json.loads((folder / "检查结果.json").read_text())
            assert meta["return_codes"] == [0, 0], folder
            own = [v for k, v in meta["streams"].items()
                   if k == "/imu/raw" or k.endswith(f"node_id={box-200}")
                   or k.startswith(f"/uwb/range | {box-200}->")]
            limits.append((max(x["first_ns"] for x in own), min(x["last_ns"] for x in own)))

            g = []
            for (raw,) in read_topic(folder, "uwb_gnss", "/gnss/fix"):
                msg = deserialize_message(raw, GnssPosition)
                if msg.node_id == box - 200:
                    g.append((msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                              int(msg.status), msg.latitude, msg.longitude, msg.altitude,
                              math.sqrt(max(msg.position_covariance[0], msg.position_covariance[4]))))
            group_gnss[box] = np.asarray(g)
            all_gnss[(group+1, box)] = group_gnss[box]

            for (raw,) in read_topic(folder, "uwb_gnss", "/uwb/range"):
                msg = deserialize_message(raw, UwbRange)
                if msg.src_id == box - 200:
                    group_uwb.setdefault((box, msg.target_id + 200), []).append(
                        (msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                         float(msg.distance), int(msg.rolling)))

            samples = []
            path = (folder / "imu_camera/imu_camera_0.db3").resolve()
            with sqlite3.connect(path.as_uri() + "?mode=ro", uri=True) as db:
                for (raw,) in db.execute("SELECT data FROM messages WHERE id % 1000 = 0 ORDER BY id"):
                    msg = deserialize_message(raw, Imu)
                    a, w = msg.linear_acceleration, msg.angular_velocity
                    samples.append((math.sqrt(a.x*a.x+a.y*a.y+a.z*a.z),
                                    math.sqrt(w.x*w.x+w.y*w.y+w.z*w.z)))
                if group == 2 and box == 202:
                    moved_imu = []
                    for (raw,) in db.execute("SELECT data FROM messages WHERE id % 100 = 0 ORDER BY id"):
                        msg = deserialize_message(raw, Imu)
                        a, w = msg.linear_acceleration, msg.angular_velocity
                        moved_imu.append((msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                                          math.sqrt(a.x*a.x+a.y*a.y+a.z*a.z),
                                          math.sqrt(w.x*w.x+w.y*w.y+w.z*w.z)))
            a = np.asarray(samples)
            imu_rows.append([group+1, box, len(samples), int(meta["streams"]["/imu/raw"]["count"]),
                             int(meta["streams"]["/imu/raw"]["backward_count"]),
                             float(np.median(a[:, 0])), float(np.quantile(a[:, 0], .95)),
                             float(np.median(a[:, 1])), float(np.quantile(a[:, 1], .95))])
            print(f"第{group+1}组 盒{box}: GNSS {len(g)}, 本机UWB {sum(len(v) for k,v in group_uwb.items() if k[0]==box)}, IMU {meta['streams']['/imu/raw']['count']}", flush=True)

        start = max(x[0] for x in limits) / 1e9
        end = min(x[1] for x in limits) / 1e9
        assert end > start
        if group == 2:
            moved_gnss = group_gnss[202]
        lat0, lon0 = np.median(group_gnss[201][:, 2:4], axis=0)
        positions = {}
        for box, g in group_gnss.items():
            valid = g[(g[:, 1] >= 0) & np.isfinite(g[:, 2:5]).all(axis=1)]
            lat, lon = valid[:, 2:4].T
            east = (lon - lon0) * 111320 * math.cos(math.radians(lat0))
            north = (lat - lat0) * 111132
            en = np.column_stack((east, north))
            positions[box] = np.median(en, axis=0)
            first = np.median(en[valid[:, 0] < start + 60], axis=0)
            last = np.median(en[valid[:, 0] > end - 60], axis=0)
            gnss_rows.append([group+1, box, len(g), len(valid),
                              {str(int(s)): int(np.sum(g[:, 1] == s)) for s in np.unique(g[:, 1])},
                              float(np.ptp(east)), float(np.ptp(north)),
                              float(np.linalg.norm(last-first)),
                              bool(np.all(g[:, 2:4] == g[:, 2:4].astype(np.float32).astype(float))),
                              float(positions[box][0]), float(positions[box][1])])

        for pair, values in sorted(group_uwb.items()):
            array = np.asarray(values)
            good = array[(array[:, 0] >= start) & (array[:, 0] <= end) & (array[:, 1] > 0)]
            d = good[:, 1]
            median = np.median(d)
            edges.append([group+1, *pair, len(array), len(d), float(median),
                          float(np.std(d)), float(np.quantile(d, .05)), float(np.quantile(d, .95)),
                          int(np.sum(np.abs(d-median) > .5)), int(np.sum(np.abs(d-median) > 1)),
                          float(np.max(np.diff(good[:, 0]))),
                          float(np.linalg.norm(positions[pair[0]]-positions[pair[1]]))])
            all_uwb[(group+1, *pair)] = good

        summaries.append({"组别": group+1, "位置": "原位置" if group < 4 else "新位置",
                          "共同开始_北京时间": datetime.fromtimestamp(start, TZ).isoformat(),
                          "共同结束_北京时间": datetime.fromtimestamp(end, TZ).isoformat(),
                          "共同秒数": round(end-start, 3),
                          "本机原始目录": {str(box): folders[box][group].name for box in folders}})

    with (OUT / "各组UWB测距统计.csv").open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["组别", "发出盒", "目标盒", "本机方向总条数", "共同时间内有效条数", "中位数米",
                         "标准差米", "5百分位米", "95百分位米", "偏离本组中位数超过0.5米条数",
                         "超过1米条数", "最大Header间隔秒", "GNSS天线水平间距中位数米"])
        writer.writerows(edges)
    with (OUT / "各组GNSS位置统计.csv").open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["组别", "盒号", "本机总条数", "有效位置条数", "状态计数", "东向极差米",
                         "北向极差米", "首末一分钟中位位置差米", "经纬度为float32量化", "组内中位东向米", "组内中位北向米"])
        writer.writerows(gnss_rows)
    with (OUT / "各组车载IMU瞬时数据统计.csv").open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["组别", "盒号", "抽样条数", "总条数", "Header回退次数", "加速度模长中位数米每秒平方",
                         "加速度模长95百分位米每秒平方", "角速度模长中位数弧度每秒", "角速度模长95百分位弧度每秒"])
        writer.writerows(imu_rows)
    (OUT / "各组共同时间与原包目录.json").write_text(json.dumps(summaries, ensure_ascii=False, indent=2)+"\n")

    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=font).get_name(),
                         "axes.unicode_minus": False})
    fig, axes = plt.subplots(3, 2, figsize=(14, 9), sharex="col")
    for col, offset in enumerate((0, 4)):
        for row, pair in enumerate(((201, 202), (201, 203), (202, 203))):
            ax = axes[row, col]
            for group in range(offset+1, offset+5):
                a = all_uwb[(group, *pair)]
                # 1秒中位数仅用于看时间变化；统计表仍使用全部原始测距。
                second = np.floor(a[:, 0]).astype(int)
                u, idx = np.unique(second, return_inverse=True)
                med = np.array([np.median(a[idx == i, 1]) for i in range(len(u))])
                ax.plot((u-u[0])/60, med, lw=.8, label=f"第{group}组")
            ax.set_ylabel(f"{pair[0]}→{pair[1]}距离（米）")
            ax.grid(alpha=.2)
            ax.legend(loc="upper right", ncol=2)
            if row == 0:
                ax.set_title("原位置" if col == 0 else "新位置")
        axes[2, col].set_xlabel("本组开始后的时间（分钟）")
    fig.tight_layout()
    fig.savefig(OUT / "三对UWB测距八组对照.png", dpi=180)
    plt.close(fig)

    g = moved_gnss
    first = g[g[:, 0] < g[0, 0] + 60]
    lat0, lon0 = np.median(first[:, 2:4], axis=0)
    east = (g[:, 3] - lon0) * 111320 * math.cos(math.radians(lat0))
    north = (g[:, 2] - lat0) * 111132
    fig, ax = plt.subplots(figsize=(9, 3.5))
    ax.plot((g[:, 0] - g[0, 0]) / 60, np.hypot(east, north), lw=1.5)
    ax.set(title="第3组202盒：GNSS记录的位置变化", xlabel="本组开始后的时间（分钟）",
           ylabel="相对起始位置的水平位移（米）")
    ax.grid(alpha=.25)
    fig.tight_layout()
    fig.savefig(OUT / "202盒第3组GNSS位置变化.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(12, 4), sharex=True)
    for ax, pair in zip(axes, ((201, 202), (201, 203), (202, 203))):
        rows = [r for r in edges if r[1:3] == list(pair)]
        ax.plot(range(1, 9), [r[5] for r in rows], "o-", label="UWB测距中位数")
        ax.plot(range(1, 9), [r[12] for r in rows], "s-", label="GNSS天线水平间距")
        ax.axvline(4.5, color="0.55", ls="--", lw=.8)
        ax.set(title=f"{pair[0]}—{pair[1]}", xlabel="采集组别", xticks=range(1, 9))
        ax.grid(alpha=.25)
        ax.legend(loc="upper right", fontsize=8)
    axes[0].set_ylabel("距离（米）")
    fig.suptitle("三对车间距离：前4组原位置，后4组新位置；第3组202盒中途移动")
    fig.tight_layout()
    fig.savefig(OUT / "GNSS与UWB车间距离八组对照.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for ax, pair in zip(axes, ((201, 202), (201, 203), (202, 203))):
        values = [all_uwb[(group, *pair)][:, 1] for group in range(1, 9)]
        ax.boxplot(values, whis=(5, 95), showfliers=False, labels=[str(g) for g in range(1, 9)])
        ax.axvline(4.5, color="0.5", ls="--", lw=.8)
        ax.set_ylabel(f"{pair[0]}→{pair[1]}（米）")
        ax.grid(axis="y", alpha=.25)
    axes[-1].set_xlabel("采集组别（前4组原位置，后4组新位置）")
    fig.suptitle("各组UWB测距分布：箱体为25%～75%，须线为5%～95%")
    fig.tight_layout()
    fig.savefig(OUT / "八组UWB测距分布.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for ax, pair in zip(axes, ((201, 202), (201, 203), (202, 203))):
        for group in range(5, 9):
            a = all_uwb[(group, *pair)]
            second = np.floor(a[:, 0]).astype(int)
            u, idx = np.unique(second, return_inverse=True)
            med = np.array([np.median(a[idx == i, 1]) for i in range(len(u))])
            ax.plot((u-u[0])/60, med, lw=.8, label=f"第{group}组")
        ax.set_ylabel(f"{pair[0]}→{pair[1]}距离（米）")
        ax.grid(alpha=.25)
        ax.legend(loc="upper right", ncol=4)
    axes[-1].set_xlabel("本组开始后的时间（分钟）；每点为该秒测距中位数")
    fig.suptitle("新位置四组UWB测距过程")
    fig.tight_layout()
    fig.savefig(OUT / "新位置UWB测距秒级曲线.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(12, 4))
    for ax, group in zip(axes, (1, 4, 5)):
        points = [(box, *next(r for r in gnss_rows if r[0] == group and r[1] == box)[-2:])
                  for box in (201, 202, 203)]
        for box, east, north in points:
            ax.scatter(east, north, s=70)
            ax.annotate(str(box), (east, north), xytext=(5, 5), textcoords="offset points")
        ax.plot([p[1] for p in points] + [points[0][1]],
                [p[2] for p in points] + [points[0][2]], color="0.55", lw=.8)
        ax.set(title=f"第{group}组", xlabel="相对201的东向（米）", ylabel="相对201的北向（米）")
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=.25)
    fig.suptitle("GNSS坐标给出的三盒平面布局；第4组202已移动，第5组换位置")
    fig.tight_layout()
    fig.savefig(OUT / "三盒GNSS平面布局.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for box in (201, 202, 203):
        sigmas = [np.median(all_gnss[(group, box)][:, 5])*100 for group in range(1, 9)]
        axes[0].plot(range(1, 9), sigmas, "o-", label=f"{box}盒")
    axes[0].set(title="GNSS消息报告的水平单轴标准差中位数", xlabel="采集组别",
                ylabel="标准差（厘米）", xticks=range(1, 9))
    axes[0].grid(alpha=.25)
    axes[0].legend(loc="upper right")
    event = all_gnss[(3, 203)][:, [0, 5, 1]]
    peak = np.argmax(event[:, 1])
    near = event[(event[:, 0] >= event[peak, 0]-8) & (event[:, 0] <= event[peak, 0]+8)]
    axes[1].plot(near[:, 0]-event[peak, 0], near[:, 1], "o-")
    axes[1].set(title="第3组203盒短暂异常段", xlabel="距最大值时刻（秒）",
                ylabel="水平单轴标准差最大值（米）")
    axes[1].grid(alpha=.25)
    fig.suptitle("GNSS消息报告的水平位置标准差")
    fig.tight_layout()
    fig.savefig(OUT / "GNSS报告不确定度.png", dpi=180)
    plt.close(fig)

    g = moved_gnss
    imu = np.asarray(moved_imu)
    t0 = g[0, 0]
    first = g[g[:, 0] < t0+60]
    lat0, lon0 = np.median(first[:, 2:4], axis=0)
    east = (g[:, 3] - lon0) * 111320 * math.cos(math.radians(lat0))
    north = (g[:, 2] - lat0) * 111132
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot((g[:, 0]-t0)/60, np.hypot(east, north))
    axes[0].set_ylabel("GNSS水平位移（米）")
    axes[1].plot((imu[:, 0]-t0)/60, imu[:, 1])
    axes[1].set_ylabel("加速度模长（米/秒²）")
    axes[2].plot((imu[:, 0]-t0)/60, imu[:, 2])
    axes[2].set_ylabel("角速度模长（弧度/秒）")
    for ax in axes:
        ax.set_xlim(3.5, 5.5)
        ax.grid(alpha=.25)
    axes[-1].set_xlabel("第3组开始后的时间（分钟）")
    fig.suptitle("第3组202盒移动时的GNSS与车载IMU瞬时数据")
    fig.tight_layout()
    fig.savefig(OUT / "202盒移动时GNSS与IMU对照.png", dpi=180)
    plt.close(fig)
    print(f"结果目录：{OUT}")


if __name__ == "__main__":
    main()
