#!/usr/bin/env python3
"""在三盒录包的分析副本上，用普通GNSS位置对照UWB队形几何。"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager


def load(path):
    return np.loadtxt(path, delimiter=",", skiprows=1, encoding="utf-8-sig", ndmin=2)


def nearest(data, seconds):
    times = data[:, 0] * 60
    at = np.searchsorted(times, seconds)
    choices = [index for index in (at - 1, at) if 0 <= index < len(data)]
    index = min(choices, key=lambda item: abs(times[item] - seconds))
    return data[index], abs(times[index] - seconds)


def metrics(values):
    return {
        "count": len(values),
        "median_m": float(np.median(values)),
        "p95_m": float(np.quantile(values, 0.95)),
        "p99_m": float(np.quantile(values, 0.99)),
        "max_m": float(np.max(values)),
        "within_10m": int(np.sum(values <= 10)),
        "within_10m_ratio": float(np.mean(values <= 10)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="从原始包副本生成的分析目录")
    args = parser.parse_args()
    folder = args.folder
    gnss = {box: load(folder / f"盒{box}_GNSS轨迹.csv") for box in (201, 202, 203)}
    geometry = load(folder / "同轮三边恢复的队形.csv")
    assert np.all(np.diff(geometry[:, 0]) >= 0), "同轮三边数据需按消息头时间排序"

    rows = []
    counts = {"201参考历元": len(gnss[201]), "三盒同期GNSS": 0, "同期有效三边": 0, "GNSS基线过短": 0}
    for first in gnss[201]:
        seconds = first[0] * 60
        second, dt2 = nearest(gnss[202], seconds)
        third, dt3 = nearest(gnss[203], seconds)
        if max(dt2, dt3) > 0.5:
            rows.append((first[0], "GNSS不同期") + ("",) * 9)
            continue
        counts["三盒同期GNSS"] += 1
        triangle, dt = nearest(geometry, seconds)
        if dt > 0.5:
            rows.append((first[0], "同秒无有效三边") + ("",) * 9)
            continue
        counts["同期有效三边"] += 1
        baseline = second[1:3] - first[1:3]
        target = third[1:3] - first[1:3]
        length = np.linalg.norm(baseline)
        if length < 0.5:
            counts["GNSS基线过短"] += 1
            rows.append((first[0], "GNSS基线过短") + ("",) * 9)
            continue
        gnss_x = np.dot(target, baseline) / length
        gnss_y = (baseline[0] * target[1] - baseline[1] * target[0]) / length
        # GNSS只用于设定对照坐标方向和选择镜像；这里不评价独立航向恢复能力。
        uwb_x, uwb_y = triangle[4], np.copysign(triangle[5], gnss_y)
        error202 = abs(triangle[1] - length)
        error203 = np.hypot(uwb_x - gnss_x, uwb_y - gnss_y)
        rows.append((first[0], "可对照", error202, error203, length, np.hypot(*target),
                     np.linalg.norm(second[1:3] - third[1:3]), triangle[1], triangle[2], triangle[3], dt))

    with (folder / "普通GNSS参考_逐秒对照.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["距共同开始分钟", "状态", "202相对位置差米", "203相对位置差米", "GNSS_201至202距离米", "GNSS_201至203距离米", "GNSS_202至203距离米", "UWB_201至202距离米", "UWB_201至203距离米", "UWB_202至203距离米", "GNSS与三边时间差秒"])
        writer.writerows(rows)

    evaluated = np.array([(row[0], row[2], row[3]) for row in rows if row[1] == "可对照"], dtype=float)
    phases = {"起始静止": (0, 29), "队形调整": (29, 35), "机动": (35, 82), "机动收尾": (82, 83), "结束静止": (83, 90), "全程": (0, 90)}
    summary = {
        "口径": "三盒GNSS消息头相差不超过0.5秒；取离201 GNSS历元不超过0.5秒的同轮有效UWB三边；GNSS设定201→202坐标轴和203镜像侧；异常测距不按10米阈值预先删除。",
        "含义": "结果是UWB三边几何相对普通GNSS的对照，不是独立运行的融合定位算法误差。",
        "清洗": {**counts, "可对照": len(evaluated), "同期GNSS覆盖率": counts["三盒同期GNSS"] / counts["201参考历元"], "三边对照覆盖率": len(evaluated) / counts["三盒同期GNSS"]},
        "分段结果": {},
    }
    for label, (start, end) in phases.items():
        part = evaluated[(evaluated[:, 0] >= start) & (evaluated[:, 0] < end)]
        gnss_same = int(sum(start <= row[0] < end and row[1] != "GNSS不同期" for row in rows))
        summary["分段结果"][label] = {
            "三盒同期GNSS历元": gnss_same,
            "可对照历元": len(part),
            "三边对照覆盖率": len(part) / gnss_same if gnss_same else None,
            "202": metrics(part[:, 1]) if len(part) else None,
            "203": metrics(part[:, 2]) if len(part) else None,
            "两盒同时在10米内": int(np.sum((part[:, 1] <= 10) & (part[:, 2] <= 10))),
        }
    (folder / "普通GNSS参考_10米对照摘要.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(2, 1, figsize=(13, 7), sharex=True)
    for axis, (box, column, color) in zip(axes, ((202, 1, "#0072B2"), (203, 2, "#D55E00"))):
        axis.plot(evaluated[:, 0], evaluated[:, column], color=color, linewidth=0.7, label=f"{box}盒相对位置差")
        high = evaluated[:, column] > 10
        axis.scatter(evaluated[high, 0], evaluated[high, column], color="red", s=12, label="超过10米")
        axis.axhline(10, color="black", linestyle="--", linewidth=0.9, label="10米参考线")
        axis.set_ylabel("相对位置差（米）")
        axis.grid(alpha=0.2)
        axis.legend(loc="upper right")
    axes[-1].set_xlabel("自共同记录开始的时间（分钟）")
    fig.tight_layout()
    fig.savefig(folder / "普通GNSS参考_相对位置差.png", dpi=180)
    plt.close(fig)
    print(json.dumps(summary["清洗"], ensure_ascii=False))
    for label, result in summary["分段结果"].items():
        if result["可对照历元"]:
            print(label, result["可对照历元"], "202/203第95百分位（米）", round(result["202"]["p95_m"], 2), round(result["203"]["p95_m"], 2))


if __name__ == "__main__":
    main()
