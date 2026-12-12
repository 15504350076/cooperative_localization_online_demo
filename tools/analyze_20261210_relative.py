#!/usr/bin/env python3
"""复核12月10日三盒GNSS与UWB相对几何；原始bag只读。"""

import csv
import json
import sqlite3
from datetime import datetime, timezone
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from cooperative_interfaces.msg import GnssPosition
from matplotlib import font_manager
from rclpy.serialization import deserialize_message


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "data/analysis_20261210"
BAGS = {
    201: ROOT / "data/preflight_box201_20261210_072109_866815",
    202: ROOT / "data/preflight_box202_20261210_072117_693000",
    203: ROOT / "data/preflight_box203_20261210_072120_291329",
}
PHASES = {
    "起始静止": (datetime(2026, 12, 10, 7, 21, 22, tzinfo=timezone.utc).timestamp(),
             datetime(2026, 12, 10, 7, 31, 18, tzinfo=timezone.utc).timestamp()),
    "机动": (datetime(2026, 12, 10, 7, 31, 18, tzinfo=timezone.utc).timestamp(),
           datetime(2026, 12, 10, 8, 47, 33, tzinfo=timezone.utc).timestamp()),
    "结束静止": (datetime(2026, 12, 10, 8, 47, 33, tzinfo=timezone.utc).timestamp(),
             datetime(2026, 12, 10, 8, 57, 48, tzinfo=timezone.utc).timestamp()),
}


def stats(values):
    return {"样本": int(len(values)), "中位数": float(np.median(values)),
            "均方根": float(np.sqrt(np.mean(values**2))),
            "95百分位": float(np.quantile(values, .95)),
            "最大值": float(np.max(values))}


def nearest(reference, query):
    index = np.searchsorted(reference, query).clip(1, len(reference) - 1)
    return np.where(np.abs(reference[index - 1] - query) <
                    np.abs(reference[index] - query), index - 1, index)


def main():
    OUT.mkdir(exist_ok=True)
    gnss = {}
    for box, folder in BAGS.items():
        db = folder / "uwb_gnss/uwb_gnss_0.db3"
        with sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True) as con:
            topic = con.execute("SELECT id FROM topics WHERE name='/gnss/fix'").fetchone()[0]
            rows = []
            for (raw,) in con.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY id", (topic,)):
                msg = deserialize_message(raw, GnssPosition)
                if msg.node_id == box - 200:
                    rows.append((msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                                 msg.latitude, msg.longitude, msg.altitude, msg.status))
        gnss[box] = np.asarray(rows)
    gnss_status = {str(box): {str(int(status)): int(np.sum(rows[:, 4] == status))
                              for status in np.unique(rows[:, 4])}
                   for box, rows in gnss.items()}
    float32_coordinates = {str(box): bool(np.all(rows[:, 1:3] ==
                                                rows[:, 1:3].astype(np.float32).astype(float)))
                           for box, rows in gnss.items()}

    # 用WGS84地心坐标差投影到首帧附近的东、北、天坐标；不先对GNSS轨迹平滑。
    lat0, lon0 = np.radians(np.median(gnss[201][0:30, 1:3], axis=0))
    s_lat, c_lat, s_lon, c_lon = np.sin(lat0), np.cos(lat0), np.sin(lon0), np.cos(lon0)
    east = np.array([-s_lon, c_lon, 0.0])
    north = np.array([-s_lat * c_lon, -s_lat * s_lon, c_lat])
    up = np.array([c_lat * c_lon, c_lat * s_lon, s_lat])
    e2 = 6.69437999014e-3
    for box, rows in gnss.items():
        lat, lon = np.radians(rows[:, 1]), np.radians(rows[:, 2])
        n = 6378137.0 / np.sqrt(1.0 - e2 * np.sin(lat)**2)
        xyz = np.column_stack(((n + rows[:, 3]) * np.cos(lat) * np.cos(lon),
                               (n + rows[:, 3]) * np.cos(lat) * np.sin(lon),
                               (n * (1.0 - e2) + rows[:, 3]) * np.sin(lat)))
        gnss[box] = np.column_stack((rows[:, 0], xyz @ east, xyz @ north,
                                      xyz @ up, rows[:, 4]))

    # 同一rolling号、消息头跨度不超过10毫秒，对应在线UWB队形的三边输入。
    links = [np.loadtxt(OUT / f"盒{a}到{b}_UWB.csv", delimiter=",", skiprows=1)
             for a, b in ((201, 202), (201, 203), (202, 203))]
    rolling, i, j = np.intersect1d(links[0][:, 2].astype(int),
                                   links[1][:, 2].astype(int), return_indices=True)
    _, k, m = np.intersect1d(rolling, links[2][:, 2].astype(int), return_indices=True)
    i, j = i[k], j[k]
    times = np.vstack((links[0][i, 0], links[1][j, 0], links[2][m, 0])) / 1e9
    d = np.vstack((links[0][i, 1], links[1][j, 1], links[2][m, 1]))
    aligned = times.max(axis=0) - times.min(axis=0) <= .010
    positive = (d > 0).all(axis=0)
    triangle = (d[0] + d[1] > d[2]) & (d[0] + d[2] > d[1]) & (d[1] + d[2] > d[0])
    x = np.divide(d[0]**2 + d[1]**2 - d[2]**2, 2 * d[0],
                  out=np.zeros(len(i)), where=d[0] > 0)
    height = np.sqrt(np.maximum(0, d[1]**2 - x**2))
    valid = aligned & positive & triangle & (height >= .001)
    u = np.column_stack((times[0, valid], d[:, valid].T, x[valid], height[valid]))
    u = u[np.argsort(u[:, 0])]

    ref = gnss[201]
    j2, j3 = nearest(gnss[202][:, 0], ref[:, 0]), nearest(gnss[203][:, 0], ref[:, 0])
    ju = nearest(u[:, 0], ref[:, 0])
    paired = ((np.abs(gnss[202][j2, 0] - ref[:, 0]) <= .2) &
              (np.abs(gnss[203][j3, 0] - ref[:, 0]) <= .2) &
              (np.abs(u[ju, 0] - ref[:, 0]) <= .15) &
              (ref[:, 4] == 2) & (gnss[202][j2, 4] == 2) &
              (gnss[203][j3, 4] == 2))
    t = ref[paired, 0]
    r2 = gnss[202][j2[paired], 1:4] - ref[paired, 1:4]
    r3 = gnss[203][j3[paired], 1:4] - ref[paired, 1:4]
    z = u[ju[paired]]
    length = np.linalg.norm(r2[:, :2], axis=1)
    gx = np.sum(r2[:, :2] * r3[:, :2], axis=1) / length
    gy = (r2[:, 0] * r3[:, 1] - r2[:, 1] * r3[:, 0]) / length
    # 镜像无关的误差只评价三边形状，不把GNSS提供的方向算作算法输出。
    shape_202 = np.abs(z[:, 1] - length)
    shape_203 = np.hypot(z[:, 4] - gx, z[:, 5] - np.abs(gy))
    signed_203 = np.hypot(z[:, 4] - gx, z[:, 5] - gy)
    initial_sign = np.sign(np.median(gy[t < PHASES["起始静止"][1]]))
    initial_side_203 = np.hypot(z[:, 4] - gx, initial_sign * z[:, 5] - gy)
    horizontal = np.column_stack((length, np.linalg.norm(r3[:, :2], axis=1),
                                   np.linalg.norm((r3 - r2)[:, :2], axis=1)))
    spatial = np.column_stack((np.linalg.norm(r2, axis=1), np.linalg.norm(r3, axis=1),
                                np.linalg.norm(r3 - r2, axis=1)))
    residual = z[:, 1:4] - spatial
    summary = {
        "口径": "三盒本机GNSS状态2、202/203与201的GNSS Header差≤0.2秒；UWB三边同rolling且Header跨度≤10毫秒，离201 GNSS历元≤0.15秒。WGS84转ENU；GNSS天线与UWB标签杆臂未知。",
        "GNSS状态2含义": "设备方源码把GGA质量4(固定)和5(浮点)都映射为2；本包无法逐帧区分。",
        "GNSS经纬度精度": "本包经纬度数值全部等于float32舍入值，约0.424米北向、0.702米东向量化台阶；不能据此验证厘米级定位。",
        "各盒本机GNSS状态计数": gnss_status,
        "各盒经纬度均与float32舍入值一致": float32_coordinates,
        "三边": {"同rolling": int(len(i)), "10毫秒内": int(aligned.sum()),
                 "几何有效": int(valid.sum()), "无效或不成三角": int((aligned & ~valid).sum())},
        "GNSS历元": {"201本机": int(len(ref)), "可对照": int(len(t))},
        "分段时间_北京时间": {"起始静止": "15:21:22—15:31:18",
                             "机动": "15:31:18—16:47:33",
                             "结束静止": "16:47:33—16:57:48"},
        "初始队形203侧符号": int(initial_sign),
        "分阶段": {},
    }
    with (OUT / "逐秒相对几何对照.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["GNSS_Header秒", "201到202水平距离米", "201到203水平距离米",
                    "202到203水平距离米", "UWB_201到202米", "UWB_201到203米", "UWB_202到203米",
                    "202形状差米", "203镜像无关形状差米", "203固定初始侧位置差米", "203真实侧符号",
                    "GNSS_201到202东米", "GNSS_201到202北米", "GNSS_201到203东米", "GNSS_201到203北米",
                    "UWB_202局部X米", "UWB_203局部X米", "UWB_203局部Y米"])
        w.writerows(zip(t, *horizontal.T, *z[:, 1:4].T, shape_202, shape_203,
                        initial_side_203, np.sign(gy), *r2[:, :2].T, *r3[:, :2].T,
                        z[:, 1], z[:, 4], z[:, 5]))
    for label, (lo, hi) in PHASES.items():
        mask = (t >= lo) & (t < hi)
        item = {"历元": int(mask.sum()), "202形状差米": stats(shape_202[mask]),
                "203镜像无关形状差米": stats(shape_203[mask]),
                "203固定初始侧位置差米": stats(initial_side_203[mask]),
                "203与初始侧相反历元": int(np.sum(np.sign(gy[mask]) != initial_sign)),
                "UWB减GNSS三维距离米": {f"{a}—{b}": stats(np.abs(residual[mask, edge]))
                                         for edge, (a, b) in enumerate(((201, 202), (201, 203), (202, 203)))},
                "GNSS水平间距最大米": {f"{a}—{b}": float(np.max(horizontal[mask, edge]))
                                        for edge, (a, b) in enumerate(((201, 202), (201, 203), (202, 203)))}}
        summary["分阶段"][label] = item
    summary["全程"] = {"202形状差米": stats(shape_202),
                       "203镜像无关形状差米": stats(shape_203),
                       "203固定初始侧位置差米": stats(initial_side_203),
                       "三边形状均≤1米比例": float(np.mean((shape_202 <= 1) & (shape_203 <= 1))),
                       "三边形状均≤10米比例": float(np.mean((shape_202 <= 10) & (shape_203 <= 10))),
                       "203与初始侧相反历元": int(np.sum(np.sign(gy) != initial_sign))}
    (OUT / "相对几何评估.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")

    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({"font.family": font_manager.FontProperties(fname=font).get_name(),
                         "axes.unicode_minus": False})
    minute = (t - PHASES["起始静止"][0]) / 60
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    for ax, values, name in zip(axes, (shape_202, shape_203, initial_side_203),
                                ("202：三边形状与GNSS之差", "203：镜像无关形状差", "203：仅用初始侧别的位置差")):
        ax.plot(minute, values, linewidth=.6, label=name)
        ax.axhline(1, color="tab:red", linestyle="--", linewidth=.8, label="1米参考线")
        for boundary in (PHASES["机动"][0], PHASES["结束静止"][0]):
            ax.axvline((boundary - PHASES["起始静止"][0]) / 60, color="gray", linewidth=.8)
        ax.set_ylabel("差值（米）")
        ax.grid(alpha=.2)
        ax.legend(loc="upper right")
    axes[-1].set_xlabel("距三盒公共记录开始的时间（分钟）")
    fig.tight_layout()
    fig.savefig(OUT / "三车相对几何与GNSS对照.png", dpi=180)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 7))
    for relative, box, color in ((r2, 202, "tab:blue"), (r3, 203, "tab:orange")):
        ax.plot(relative[:, 0], relative[:, 1], color=color, linewidth=.6,
                label=f"GNSS计算的201→{box}相对位置")
        ax.scatter(relative[0, 0], relative[0, 1], marker="o", color=color, s=25)
        ax.scatter(relative[-1, 0], relative[-1, 1], marker="x", color=color, s=35)
    ax.scatter(0, 0, marker="+", color="black", s=60, label="201（相对原点）")
    ax.set_xlabel("相对201的东向位置（米）")
    ax.set_ylabel("相对201的北向位置（米）")
    ax.axis("equal")
    ax.grid(alpha=.2)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT / "GNSS计算的三车相对轨迹.png", dpi=180)
    plt.close(fig)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
