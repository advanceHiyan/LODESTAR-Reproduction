#!/usr/bin/env python3
"""Plot the history audit directly from the two public aggregate tables."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
import numpy as np


def rows(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def plot(folder, output):
    font = next((n for n in ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei"]
                 if n in {f.name for f in font_manager.fontManager.ttflist}), None)
    def text(zh, en):
        return zh if font else en
    navy, gray, grid = "#102d42", "#4b6377", "#dfe8ee"
    blue, orange, teal = "#245aa7", "#c44a1a", "#007e73"
    cfg = {"axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False,
           "axes.edgecolor": grid, "axes.unicode_minus": False, "font.size": 11,
           "xtick.color": gray, "ytick.color": gray, "axes.labelcolor": gray}
    if font:
        cfg["font.sans-serif"] = [font, "DejaVu Sans"]
    by_name = {r["run"]: r for r in rows(folder/"history_primary.csv")}
    ages = [r for r in rows(folder/"history_ages.csv") if r["run"] == "repeat"]
    with plt.rc_context(cfg):
        fig = plt.figure(figsize=(13.5, 7.8))
        fig.text(.04, .93, text("Hawkins 长廊  /  历史帧能改变多少位置估计？",
                                 "Hawkins Long Corridor  /  How much do old scans change the pose?"),
                 color=navy, weight="bold", fontsize=20)
        fig.text(.04, .875, text("同一帧的最后一次线性化  ·  固定先验和匹配  ·  比较是否加入固定点",
                                 "Last linearization of each update  /  Same prior and matches, with and without fixed rows"),
                 color=gray)
        def title(x, y, s):
            fig.text(x, y, s, color=navy, fontsize=13, weight="bold")
        title(.04, .785, text("旧版固定点的直接影响随锚点年龄减弱",
                              "Older anchors have little immediate effect in the original run"))
        title(.59, .785, text("完整轨迹的位置 RMSE（米）", "Whole-track RMSE (m)"))
        fig.text(.04, .736, text("按本轮最老固定点的年龄分组，显示位置增量差的第 95 百分位",
                                 "95th percentile of the position-step difference by oldest anchor age"),
                 color=gray, fontsize=10)
        left = fig.add_axes([.14, .425, .35, .257])
        left.set_xscale("log")
        left.set_xlim(1e-6, 1.)
        left.set_xticks([1e-6, 1e-4, .01, 1.], ["0.000001", "0.0001", "0.01", "1"])
        left.set_xlabel(text("位置增量差（毫米，对数轴）", "Step difference (mm, log scale)"), fontsize=10)
        left.set_yticks([2, 1, 0], [text("不足 1 秒", "<1 s"), text("1 至 10 秒", "1–10 s"), text("10 秒及以上", "≥10 s")])
        left.set_ylim(-.55, 2.55)
        left.grid(axis="x", color=grid)
        left.tick_params(length=0, pad=8)
        for i, r in enumerate(ages):
            value = 1000*float(r["p95_delta_m"])
            left.hlines(2-i, 1e-6, value, color=orange, linewidth=2.4)
            left.scatter([value], [2-i], color=orange, s=58, zorder=4)
            left.annotate(f"{value:.3g}", (value, 2-i), xytext=(9, 0), textcoords="offset points",
                          va="center", color=navy, fontsize=11, weight="bold")
        right = fig.add_axes([.695, .263, .258, .425])
        keys = ["baseline", "repeat", "tempered", "once", "disjoint"]
        names = [text("单帧", "Single"), text("旧版重复使用", "Repeated"),
                 text("逐次减权", "Tempered"), text("严格去重", "Once"), text("分组预留", "Disjoint")]
        y = np.arange(len(names))[::-1]
        for offset, prefix, color, label in [(.17, "", blue, text("首帧启动", "Start of bag")),
                                             (-.17, "quiet_", teal, text("静稳触发", "Quiet start"))]:
            values = [float(by_name[prefix+k]["rmse_m"]) for k in keys]
            right.barh(y+offset, values, .285, color=color, label=label, zorder=3)
            for j, value in enumerate(values):
                right.text(value+.04, y[j]+offset, f"{value:.4f}", color=color, va="center", fontsize=9)
        right.set_yticks(y, names)
        right.set_xticks([0, 1, 2, 3])
        right.set_xlim(0, 3.65)
        right.tick_params(length=0, pad=7)
        right.grid(axis="x", color=grid)
        right.legend(frameon=False, bbox_to_anchor=(-.02, 1.0), loc="lower left", borderaxespad=0,
                     fontsize=10, ncol=2, handlelength=1.3)
        a = ages[-1]
        title(.04, .221, text(f"最老固定点达到 10 秒的 {int(a['updates']):,} 次更新",
                              f"{int(a['updates']):,} updates with an anchor at least 10 s old"))
        fig.text(.04, .166, text(f"平移条件数中位数由 {float(a['median_chi_before']):.2f} 降至 {float(a['median_chi_after']):.2f}，"
                                 "位置增量差仍接近零。",
                                 "The median condition number fell, with almost no position effect."),
                 color=navy, fontsize=11)
        fig.text(.04, .056, text("左图仅衡量最后一步的直接影响。右图包含后续重匹配和地图反馈。两种起点分别配对 1,363 和 1,353 个真值时刻。",
                                 "Left: last-step effect only. Right: full replays including map feedback, with 1,363 and 1,353 reference matches."),
                 color=gray, fontsize=10)
        fig.savefig(output, dpi=135, facecolor="white")
        plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("choose a new output path")
    plot(args.folder, args.output)
