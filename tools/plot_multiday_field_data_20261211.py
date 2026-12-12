"""从已提取的实测CSV绘制12月2、4、10日补充图；不改原始录包。"""

import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "data/multiday_figures_20261211"
OUT.mkdir(parents=True, exist_ok=True)
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False, "font.size": 11})


def rows(path):
    with (ROOT / path).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


# 12月2日：六条实际测距流的离散程度与5～95%范围。
u = rows("data/field_support_20261202/static_10min_three_groups/第1组/分析/UWB静止测距统计.csv")
fig, ax = plt.subplots(figsize=(10, 5.2))
x = np.arange(len(u))
med = np.array([float(r["中位数（米）"]) for r in u])
lo = np.array([float(r["第5百分位（米）"]) for r in u])
hi = np.array([float(r["第95百分位（米）"]) for r in u])
ax.errorbar(x, med, yerr=[med - lo, hi - med], fmt="o", capsize=5, color="#24547a", label="中位数及第5～95百分位")
ax.set_xticks(x, [r["测距方向"] for r in u])
ax.set_ylabel("UWB测距（米）")
ax.set_xlabel("本机发出的测距方向")
ax.grid(axis="y", alpha=.25)
ax.legend(loc="upper right")
fig.tight_layout()
fig.savefig(OUT / "12月2日六方向静止测距分布.png", dpi=170)
plt.close(fig)

# 12月4日：逐秒有效对照的绝对位置差，按记录中的实测过程分段。
d = rows("data/field_support_20261204/三盒工作副本_20261204/分析结果/普通GNSS参考_逐秒对照.csv")
fig, axs = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
t = np.array([float(r["距共同开始分钟"]) for r in d])
for ax, col, label, color in zip(axs, ["202相对位置差米", "203相对位置差米"], ["202", "203"], ["#24547a", "#b75c35"]):
    v = np.array([float(r[col]) if r[col] else np.nan for r in d])
    ax.scatter(t, v, s=2, color=color, alpha=.5, rasterized=True)
    ax.set_ylabel(f"{label}位置差（米）")
    ax.grid(alpha=.2)
    for z in [29, 35, 82, 83]:
        ax.axvline(z, color="gray", linewidth=.7, linestyle="--")
axs[-1].set_xlabel("距三盒共同Header起点的时间（分钟）")
fig.tight_layout()
fig.savefig(OUT / "12月4日逐秒相对位置差全程.png", dpi=170)
plt.close(fig)

# 12月10日：UWB几何与GNSS参考的逐秒对照，保留全部实际可对照历元。
d = rows("data/analysis_20261210/逐秒相对几何对照.csv")
t0 = float(d[0]["GNSS_Header秒"])
t = np.array([(float(r["GNSS_Header秒"]) - t0) / 60 for r in d])
fig, axs = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)
for ax, col, name, color in zip(axs, ["202形状差米", "203镜像无关形状差米"], ["202", "203"], ["#24547a", "#b75c35"]):
    v = np.array([float(r[col]) for r in d])
    ax.scatter(t, v, s=2, alpha=.55, color=color, rasterized=True)
    ax.set_ylabel(f"{name}形状差（米）")
    ax.grid(alpha=.2)
    for z in [10, 86.2]:
        ax.axvline(z, color="gray", linewidth=.8, linestyle="--")
axs[-1].set_xlabel("距本轮共同Header起点的时间（分钟）")
fig.tight_layout()
fig.savefig(OUT / "12月10日UWB形状与GNSS逐秒对照.png", dpi=170)
plt.close(fig)

fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
for ax, suffix, color in zip(axs, ["201到202", "201到203", "202到203"], ["#24547a", "#b75c35", "#418564"]):
    g = np.array([float(r[f"{suffix}水平距离米"]) for r in d])
    u = np.array([float(r[f"UWB_{suffix}米"]) for r in d])
    ax.plot(t, g, color="black", linewidth=.8, label="GNSS天线水平间距")
    ax.plot(t, u, color=color, linewidth=.65, alpha=.75, label="UWB测距")
    ax.set_ylabel(f"{suffix}（米）")
    ax.grid(alpha=.2)
    ax.legend(loc="upper right", fontsize=9)
axs[-1].set_xlabel("距本轮共同Header起点的时间（分钟）")
fig.tight_layout()
fig.savefig(OUT / "12月10日三边UWB与GNSS距离逐秒对照.png", dpi=170)
plt.close(fig)

# 11月30日：短包的逐流实际条数除以该流首末消息头跨度。
short = {}
for box, path in [(202, "data/preflight_box202_20261130_102608_520146/检查结果.json"),
                  (203, "data/preflight_box203_20261130_102614_026726/检查结果.json")]:
    with (ROOT / path).open(encoding="utf-8") as f:
        short[box] = json.load(f)["streams"]

fig, axs = plt.subplots(2, 2, figsize=(10.5, 6.4))
groups = [
    ("车载IMU", ["/imu/raw"], [202, 203], axs[0, 0]),
    ("Livox点云", ["/livox/lidar"], [202, 203], axs[0, 1]),
    ("Livox内置IMU", ["/livox/imu"], [202, 203], axs[1, 0]),
    ("202盒三路JPEG图像", [
        "/box202/camera_video33/image_nv12/compressed",
        "/box202/camera_video42/image_nv12/compressed",
        "/box202/camera_video51/image_nv12/compressed",
    ], [202], axs[1, 1]),
]
for title, topics, boxes, ax in groups:
    labels, rates = [], []
    for box in boxes:
        for topic in topics:
            s = short[box][topic]
            labels.append(f"{box}" if len(topics) == 1 else topic.split("/")[2].replace("camera_", ""))
            rates.append((s["count"] - 1) * 1e9 / (s["last_ns"] - s["first_ns"]))
    xx = np.arange(len(rates))
    ax.bar(xx, rates, color=["#24547a", "#b75c35", "#418564"][:len(rates)])
    ax.set_xticks(xx, labels)
    ax.set_title(title)
    ax.set_ylabel("平均记录率（条/秒）")
    ax.set_ylim(0, max(rates) * 1.25)
    ax.grid(axis="y", alpha=.2)
    for i, rate in enumerate(rates):
        ax.text(i, rate, f"{rate:.1f}", ha="center", va="bottom", fontsize=9)
fig.tight_layout()
fig.savefig(OUT / "11月30日两盒短包逐流记录率.png", dpi=170)
plt.close(fig)

print("已生成5张实测补充图：", OUT)
