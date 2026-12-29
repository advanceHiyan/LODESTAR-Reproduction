"""Compare full-start and quiet-start trajectory errors. Called by evaluate_hawkins.py."""
import numpy as np


def plot(ref, aligned, path):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import font_manager as fm, pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator

    font = next((x for x in ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei"]
                 if x in {f.name for f in fm.fontManager.ttflist}), None)
    def label(zh, en):
        return zh if font else en

    starts = ["", "quiet_"] if "quiet_lodestar" in aligned else [""]
    for start in starts:
        if any(start + key not in aligned for key in ("baseline", "lodestar")):
            raise ValueError("Need baseline and lodestar in each plotted group")
    navy, gray, grid = "#102d42", "#4b6377", "#e0e7ed"
    colors = ["#265daf", "#ca5228"]
    labels = [label("单帧 baseline", "Single-frame baseline"), "LODESTAR"]
    peaks = [float(np.max(aligned[prefix+key][2]))
             for prefix in starts for key in ("baseline", "lodestar")]
    log_scale = max(peaks) > 10 * max(1e-9, min(peaks))
    style = {"font.size":11, "axes.spines.top":False, "axes.spines.right":False,
             "axes.spines.left":False, "axes.edgecolor":grid, "axes.unicode_minus":False,
             "xtick.color":gray, "ytick.color":gray, "axes.labelcolor":gray}
    if font:
        style["font.sans-serif"] = [font, "DejaVu Sans"]
    with plt.rc_context(style):
        fig, axes = plt.subplots(2, len(starts), squeeze=False,
                                 figsize=(13.5 if len(starts) == 2 else 8, 7.4))
        fig.subplots_adjust(left=.072, right=.977, bottom=.133, top=.738, wspace=.19,
                            hspace=.53)
        fig.text(.04, .926, label("Hawkins 长廊  /  LODESTAR 复现实验",
                                  "Hawkins Long Corridor  /  LODESTAR reproduction"),
                 fontsize=20, color=navy, weight="bold")
        fig.text(.04, .874, label("官方真值  ·  时间差不超过 10 ms  ·  SE(3) 刚体对齐  ·  不修正尺度",
                                  "Official reference  /  10 ms association  /  SE(3), no scale correction"),
                 color=gray)
        artists = [Line2D([], [], color=c, lw=2.5) for c in colors]
        artists.append(Line2D([], [], color=navy, ls="--", lw=1.7))
        fig.legend(artists, labels + [label("真值", "Ground truth")], loc="upper right",
                   ncol=3 if len(starts) == 2 else 1, frameon=False,
                   bbox_to_anchor=(.986, .97), fontsize=10)
        for j, start in enumerate(starts):
            xy, error = axes[0, j], axes[1, j]
            n = len(aligned[start+"baseline"][2])
            group = (label("等待 IMU 静稳", "Quiet IMU start") if start
                     else label("从首帧启动", "Start of bag"))
            xy.set_title(group + label(f"   ·   匹配 {n} / {len(ref)} 个真值点",
                                       f"   /   {n} of {len(ref)} matches"),
                         loc="left", pad=14, color=navy, fontsize=13, weight="bold")
            stats = []
            for key, color, text in zip(["baseline", "lodestar"], colors, labels):
                gt, odom, errors = aligned[start+key]
                xy.plot(*odom.positions_xyz[:, :2].T, color=color, lw=1.55, alpha=.94)
                error.plot(gt.timestamps-ref[0, 0], errors, lw=1.4, color=color)
                stats.append(f"{text}   {np.sqrt(np.mean(errors**2)):.3f} m")
            xy.plot(*ref[:, 1:3].T, color=navy, lw=1.25, ls=(0,(4,3)), alpha=.88)
            xy.set_aspect("equal", adjustable="datalim")
            xy.set_xlabel("X (m)")
            xy.set_ylabel("Y (m)")
            for k, stat in enumerate(stats):
                error.text(k*.51, 1.12, stat, color=colors[k], weight="bold",
                           transform=error.transAxes, fontsize=11)
            error.set_xlim(0, ref[-1,0]-ref[0,0])
            # A diverging trajectory can otherwise hide the entire baseline.
            if log_scale:
                error.set_yscale("log")
            else:
                error.set_ylim(0., max(.01, 1.08*max(peaks)))
                error.yaxis.set_major_locator(MaxNLocator(5))
            error.minorticks_off()
            error.yaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda x, _: f"{x:g}"))
            error.set_xlabel(label("距首个真值的时间 (s)", "Time from first reference (s)"))
            error.set_ylabel(label("位置误差 (m)", "Position error (m)"))
            for ax in (xy, error):
                ax.set_axisbelow(True)
                ax.grid(axis="y", color=grid, lw=.8)
                ax.tick_params(length=0, labelsize=9, pad=6)
            xy.yaxis.set_major_locator(MaxNLocator(5))
        note = (label("下排纵轴为对数刻度。", "Logarithmic error scales.") if log_scale else
                label("下排纵轴使用相同的线性刻度。", "Common linear error scale."))
        fig.text(.04, .030, label("标注数值为三维位置 RMSE。", "Labels show 3D position RMSE. ")+note,
                 fontsize=10, color=gray)
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=140, facecolor="white")
        plt.close(fig)
