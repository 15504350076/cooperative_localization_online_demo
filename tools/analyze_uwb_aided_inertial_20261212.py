#!/usr/bin/env python3
"""用实测三盒IMU推进二维相对状态，以UWB车间距离更新；GNSS只给初值和对照。"""

import csv
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from scipy.spatial.transform import Rotation

from analyze_multiday_inertial_20261212 import ROOT, binary_imu, december4_imu, december10_imu, trajectory

OUT = ROOT / "data/uwb_aided_inertial_20261212"
PRIOR = json.loads((ROOT / "data/inertial_review_20261212/机动短时惯性积分.json").read_text())
font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False})
SIGMA_RANGE = 0.5  # 离线滤波权重，非UWB硬件标称精度。
SIGMA_ACCEL = 0.2  # 相对加速度过程噪声系数；仅作本次离线试算的滤波权重。
DT = 0.02


def ranges(name, folder, lo, hi):
    rows = []
    if name in ("12月4日", "12月10日"):
        for src, dst in ((201, 202), (201, 203), (202, 203)):
            with (folder / f"盒{src}到{dst}_UWB.csv").open(encoding="utf-8-sig", newline="") as f:
                for row in csv.DictReader(f):
                    t = float(row["Header纳秒"]) / 1e9
                    if lo <= t <= hi:
                        rows.append((t, src, dst, float(row["测距米"])))
    else:
        for box in (201, 202):
            with (folder / f"uwb_own_{box}.csv").open(encoding="utf-8-sig", newline="") as f:
                for row in csv.DictReader(f):
                    t = int(row["header_ns"]) / 1e9
                    src, dst = int(row["src"]) + 200, int(row["dst"]) + 200
                    if lo <= t <= hi and src < dst:
                        rows.append((t, src, dst, float(row["distance_m"])))
    return sorted(row for row in rows if 0 < row[3] < 100)


def run(name, folder, reader, gnss_start=None):
    prior = {r["盒号"]: r for r in PRIOR if r["轮次"] == name}
    start = math.ceil(max(r["积分起点秒"] for r in prior.values()) / DT) * DT
    imu, gnss, rotations = {}, {}, {}
    end = start + 120
    for box in (201, 202, 203):
        gt, gp = trajectory(folder, box, gnss_start)
        gnss[box] = (gt, gp)
        t, w, a = reader(box, start - 1, end + 1)
        valid = np.flatnonzero(t >= start)
        t = t[valid[0]:]
        w, a = w[valid[0]:], a[valid[0]:]
        gap = np.flatnonzero(np.diff(t) > .05)
        if len(gap):
            end = min(end, float(t[gap[0]]))
        end = min(end, float(t[-1]))
        imu[box] = (t, w, a)
        roll, pitch = np.radians(prior[box]["初始横滚俯仰航向度"][:2])
        east = np.interp(start + 5, gt, gp[:, 0]) - np.interp(start - 5, gt, gp[:, 0])
        north = np.interp(start + 5, gt, gp[:, 1]) - np.interp(start - 5, gt, gp[:, 1])
        rotations[box] = Rotation.from_euler("ZYX", [math.atan2(north, east), pitch, roll])
    grid = start + np.arange(int((end - start) / DT) + 1) * DT
    end = float(grid[-1])
    measurements = ranges(name, folder, start, end)
    sampled = {}
    for box, (t, w, a) in imu.items():
        sampled[box] = (
            np.column_stack([np.interp(grid, t, w[:, j]) for j in range(3)]),
            np.column_stack([np.interp(grid, t, a[:, j]) for j in range(3)]),
            np.asarray(prior[box]["静止陀螺零偏弧度每秒"]),
        )
    p0, v0 = {}, {}
    for box, (gt, gp) in gnss.items():
        p0[box] = np.array([np.interp(start, gt, gp[:, j]) for j in range(2)])
        v0[box] = np.array([(np.interp(start + 5, gt, gp[:, j]) -
                             np.interp(start - 5, gt, gp[:, j])) / 10 for j in range(2)])
    state = np.array([*(p0[202] - p0[201]), *(v0[202] - v0[201]),
                      *(p0[203] - p0[201]), *(v0[203] - v0[201])], dtype=float)
    free = state.copy()
    cov = np.diag([.5**2, .5**2, .3**2, .3**2] * 2)
    transition = np.eye(8)
    for j in (0, 1, 4, 5):
        transition[j, j + 2] = DT
    noise = np.zeros((8, 8))
    for j in (0, 1, 4, 5):
        noise[j, j] = DT**3 / 3 * SIGMA_ACCEL**2
        noise[j, j + 2] = noise[j + 2, j] = DT**2 / 2 * SIGMA_ACCEL**2
        noise[j + 2, j + 2] = DT * SIGMA_ACCEL**2
    identity = np.eye(8)
    accepted = rejected = index = 0
    trace = []
    for k, now in enumerate(grid):
        if k:
            acceleration = {}
            for box in (201, 202, 203):
                w, a, bias = sampled[box]
                rotations[box] *= Rotation.from_rotvec((w[k - 1] - bias) * DT)
                acceleration[box] = rotations[box].apply(a[k - 1])[:2]
            relative = np.array([*(acceleration[202] - acceleration[201]),
                                 *(acceleration[203] - acceleration[201])])
            for x in (free, state):
                x[[0, 1, 4, 5]] += x[[2, 3, 6, 7]] * DT + .5 * relative * DT**2
                x[[2, 3, 6, 7]] += relative * DT
            cov = transition @ cov @ transition.T + noise
        while index < len(measurements) and measurements[index][0] <= now:
            _, src, dst, distance = measurements[index]
            index += 1
            if (src, dst) == (201, 202):
                delta, pairs = state[:2], ((0, 1),)
            elif (src, dst) == (201, 203):
                delta, pairs = state[4:6], ((4, 1),)
            else:
                delta, pairs = state[4:6] - state[:2], ((0, -1), (4, 1))
            predicted = np.linalg.norm(delta)
            if predicted < .1:
                rejected += 1
                continue
            h = np.zeros(8)
            for offset, sign in pairs:
                h[offset:offset + 2] = sign * delta / predicted
            innovation = distance - predicted
            variance = h @ cov @ h + SIGMA_RANGE**2
            if innovation**2 / variance > 25:
                rejected += 1
                continue
            gain = cov @ h / variance
            state += gain * innovation
            kh = identity - np.outer(gain, h)
            cov = kh @ cov @ kh.T + np.outer(gain, gain) * SIGMA_RANGE**2
            accepted += 1
        if k % 50 == 0:
            refs = []
            for box in (202, 203):
                gt, gp = gnss[box]
                gt0, gp0 = gnss[201]
                refs.extend([np.interp(now, gt, gp[:, j]) -
                             np.interp(now, gt0, gp0[:, j]) for j in range(2)])
            refs = np.asarray(refs)
            trace.append([now - start, *free[:2], *state[:2], *refs[:2],
                          *free[4:6], *state[4:6], *refs[2:], accepted, rejected])
    a = np.asarray(trace)
    errors = {}
    for box, cols in ((202, (1, 3, 5)), (203, (7, 9, 11))):
        raw = np.linalg.norm(a[:, cols[0]:cols[0]+2] - a[:, cols[2]:cols[2]+2], axis=1)
        fused = np.linalg.norm(a[:, cols[1]:cols[1]+2] - a[:, cols[2]:cols[2]+2], axis=1)
        errors[box] = (raw, fused)
    fig, axes = plt.subplots(2, 2, figsize=(12, 6), sharex=True)
    for col, box in enumerate((202, 203)):
        raw, fused = errors[box]
        axes[0, col].plot(a[:, 0], raw, label="仅IMU", lw=1.4)
        axes[0, col].plot(a[:, 0], fused, label="IMU＋UWB距离", lw=1.4)
        axes[0, col].set_title(f"{box}相对201：完整纵轴")
        axes[1, col].plot(a[:, 0], fused, color="tab:orange", lw=1.4)
        axes[1, col].set_title(f"{box}相对201：加入UWB后放大")
        axes[1, col].set_xlabel("共同起点后时间（秒）")
        for row in range(2):
            axes[row, col].grid(alpha=.25)
    axes[0, 0].legend(loc="upper left")
    axes[0, 0].set_ylabel("与GNSS相对位置的水平差（米）")
    axes[1, 0].set_ylabel("与GNSS相对位置的水平差（米）")
    fig.suptitle(f"{name}：车间相对位置的离线对照")
    fig.tight_layout()
    fig.savefig(OUT / f"{name}_有无UWB相对位置对照.png", dpi=170)
    plt.close(fig)
    if name == "12月9日A轮":
        fig, axes = plt.subplots(1, 2, figsize=(10, 4.5))
        for ax, box, cols in zip(axes, (202, 203), ((3, 5), (9, 11))):
            ax.plot(a[:, cols[0]], a[:, cols[0] + 1], label="IMU＋UWB距离")
            ax.plot(a[:, cols[1]], a[:, cols[1] + 1], label="GNSS相对位置")
            ax.scatter([a[0, cols[0]]], [a[0, cols[0] + 1]], marker="o", s=28, label="共同起点")
            ax.set(title=f"{box}相对201", xlabel="相对东向位置（米）", ylabel="相对北向位置（米）")
            ax.axis("equal")
            ax.grid(alpha=.25)
            ax.legend(loc="best")
        fig.suptitle("12月9日A轮：车间距离约束后的相对方向")
        fig.tight_layout()
        fig.savefig(OUT / "12月9日A轮_相对方向对照.png", dpi=170)
        plt.close(fig)
    with (OUT / f"{name}_逐秒相对位置.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["共同起点后秒", "202纯IMU东", "202纯IMU北", "202加UWB东", "202加UWB北",
                         "202GNSS东", "202GNSS北", "203纯IMU东", "203纯IMU北",
                         "203加UWB东", "203加UWB北", "203GNSS东", "203GNSS北",
                         "UWB累计接纳", "UWB累计拒绝"])
        writer.writerows(a)
    result = {"轮次": name, "共同初始Header秒": start, "可解算时长秒": float(a[-1, 0]),
              "UWB候选条数": len(measurements), "UWB接纳条数": accepted,
              "UWB拒绝条数": rejected, "二维滤波设置": {
                  "测距更新权重对应标准差米": SIGMA_RANGE, "相对加速度过程噪声系数": SIGMA_ACCEL,
                  "创新平方归一化门限": 25},
              "对照": {}}
    for box, (raw, fused) in errors.items():
        cols = (3, 5) if box == 202 else (9, 11)
        estimate, reference = a[-1, cols[0]:cols[0]+2], a[-1, cols[1]:cols[1]+2]
        result["对照"][str(box)] = {
            "仅IMU位置差RMSE米": float(np.sqrt(np.mean(raw**2))),
            "加UWB位置差RMSE米": float(np.sqrt(np.mean(fused**2))),
            "仅IMU末端位置差米": float(raw[-1]),
            "加UWB末端位置差米": float(fused[-1]),
            "末端相对方向与GNSS差度": float(np.degrees(np.arctan2(
                np.cross(reference, estimate), np.dot(reference, estimate)))),
            "末端距201长度与GNSS差米": float(np.linalg.norm(estimate) - np.linalg.norm(reference)),
        }
    return result


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cases = []
    for letter, sub in (("A", "A_1051"), ("B", "B_1439"), ("C", "C_1612")):
        folder = ROOT / f"data/offline_checks/new_three_boxes_20261209_review/{sub}"
        cases.append((f"12月9日{letter}轮", folder, lambda box, lo, hi, folder=folder:
                      binary_imu(folder, box, lo, hi), None))
    folder = ROOT / "data/offline_checks/new_three_boxes_20261205_review"
    cases.insert(0, ("12月5日", folder, lambda box, lo, hi, folder=folder:
                     binary_imu(folder, box, lo, hi), None))
    folder = ROOT / "data/field_support_20261204/三盒工作副本_20261204/分析结果"
    start_ns = json.loads((folder / "总览统计.json").read_text())["common_header_start_ns"]
    cases.insert(0, ("12月4日", folder, december4_imu, start_ns))
    folder = ROOT / "data/analysis_20261210"
    start_ns = json.loads((folder / "总览统计.json").read_text())["common_header_start_ns"]
    cases.append(("12月10日", folder, december10_imu, start_ns))
    results = [run(*case) for case in cases]
    (OUT / "六轮有无UWB对照.json").write_text(json.dumps(results, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
