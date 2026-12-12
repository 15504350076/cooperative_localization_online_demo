#!/usr/bin/env python3
"""从三盒同组 ROS 2 bag 读取各盒自身发出的 UWB 测距，绘制原始测距图。"""

import argparse
import csv
import sqlite3
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from cooperative_interfaces.msg import UwbRange
from matplotlib import font_manager
from rclpy.serialization import deserialize_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("group", type=Path, help="包含盒201、盒202、盒203的第1组目录")
    args = parser.parse_args()
    group = args.group.resolve()
    bags = {
        box: group / f"盒{box}" / "data/uwb_gnss/uwb_gnss_0.db3"
        for box in (201, 202, 203)
    }
    for bag in bags.values():
        if not bag.is_file():
            parser.error(f"缺少数据包：{bag}")

    rows = defaultdict(list)
    for box, bag in bags.items():
        with sqlite3.connect(bag.as_uri() + "?mode=ro", uri=True) as db:
            topic_id = db.execute(
                "SELECT id FROM topics WHERE name='/uwb/range'"
            ).fetchone()[0]
            for (serialized,) in db.execute(
                "SELECT data FROM messages WHERE topic_id=? ORDER BY id", (topic_id,)
            ):
                message = deserialize_message(serialized, UwbRange)
                if message.src_id == box - 200:
                    timestamp = (
                        int(message.header.stamp.sec) * 1_000_000_000
                        + int(message.header.stamp.nanosec)
                    )
                    rows[(message.src_id, message.target_id)].append(
                        (timestamp, float(message.distance), int(message.rolling))
                    )

    output = group / "分析"
    output.mkdir(exist_ok=True)
    start_ns = min(samples[0][0] for samples in rows.values())
    with (output / "UWB静止测距统计.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["测距方向", "条数", "中位数（米）", "标准差（米）", "第5百分位（米）", "第95百分位（米）", "离中位数超过0.5米的条数", "一分钟中位数最大差（米）"])
        for pair in sorted(rows):
            samples = rows[pair]
            values = np.array([sample[1] for sample in samples])
            minute_medians = [
                np.median([distance for stamp, distance, _ in samples if stamp >= start_ns + minute * 60_000_000_000 and stamp < start_ns + (minute + 1) * 60_000_000_000 and distance > 0])
                for minute in range(10)
            ]
            median = float(np.median(values))
            writer.writerow([
                f"{pair[0]}→{pair[1]}", len(values), f"{median:.3f}",
                f"{np.std(values):.3f}", f"{np.quantile(values, 0.05):.3f}",
                f"{np.quantile(values, 0.95):.3f}",
                int(np.count_nonzero(np.abs(values - median) > 0.5)),
                f"{max(minute_medians) - min(minute_medians):.3f}",
            ])

    font_file = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    font_manager.fontManager.addfont(font_file)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=font_file).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    for zoom, filename in ((False, "UWB静止测距_全量原始.png"), (True, "UWB静止测距_常态放大.png")):
        fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
        for ax, (a, b) in zip(axes, ((1, 2), (1, 3), (2, 3))):
            for pair, color in (((a, b), "#1f77b4"), ((b, a), "#d55e00")):
                samples = rows[pair]
                times = [(stamp - start_ns) / 1_000_000_000 for stamp, _, _ in samples]
                ax.scatter(times, [distance for _, distance, _ in samples], s=3, alpha=0.35, color=color, label=f"{a}→{b}" if pair == (a, b) else f"{b}→{a}")
            ax.set_ylabel(f"{a}—{b}测距（米）")
            ax.legend(loc="upper right", ncol=2)
            ax.grid(alpha=0.2)
            if zoom:
                median = np.median([distance for _, distance, _ in rows[(a, b)]])
                ax.set_ylim(median - 0.35, median + 0.35)
        axes[-1].set_xlabel("自首条测距消息起的消息时间（秒）")
        axes[-1].set_xlim(0, 600)
        fig.tight_layout()
        fig.savefig(output / filename, dpi=160)
        plt.close(fig)
    print(f"已生成：{output / 'UWB静止测距统计.csv'}及两张原始测距图")


if __name__ == "__main__":
    main()
