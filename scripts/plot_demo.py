#!/usr/bin/env python3
"""Plot the demo with common timestamps. No time alignment or pose fitting."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.ticker import ScalarFormatter
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path, help="directory produced by demo.py")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    font = next((name for name in ["Microsoft YaHei", "Noto Sans CJK SC", "SimHei"]
                 if name in {f.name for f in fm.fontManager.ttflist}), None)
    def label(cn, en):
        return cn if font else en
    if font:
        plt.rcParams["font.sans-serif"] = [font, "DejaVu Sans"]
    plt.rcParams.update({"font.size":11, "axes.spines.top":False, "axes.spines.right":False,
                         "axes.spines.left":False, "axes.spines.bottom":False, "axes.unicode_minus":False})
    truth = np.loadtxt(args.run/"truth.tum")
    with (args.run/"lodestar.csv").open() as f:
        rows = list(csv.DictReader(f))
    t0 = float(rows[0]["time"])-.1
    t = truth[:,0]-t0
    frame = np.array([float(r["time"])-t0 for r in rows])
    chi = lambda k: np.array([float(r[k]) if r["stage"]=="updated" else np.nan for r in rows])
    navy, blue, green, amber = "#132e46", "#3764ad", "#008579", "#ce7616"
    fig, ax = plt.subplots(3,1,figsize=(11,7.4),sharex=True,gridspec_kw={"height_ratios":[1.2,.85,1.25]})
    fig.subplots_adjust(left=.09,right=.965,top=.806,bottom=.105,hspace=.35)
    fig.text(.047,.927,label("合成长廊中，补点降低了条件数，定位误差仍高于单帧",
                             "Better conditioning, higher position error than single frame"),
             weight="bold",fontsize=19,color=navy)
    fig.text(.049,.871,label("合成运动测试  /  100 帧   ·   3 至 7 秒缺少端墙   ·   6.1 秒整帧无回波   ·   灰色区域标出退化区间",
                             "Synthetic rig  /  100 scans    •    Missing end walls from 3 to 7 s (shaded)    •    No returns at 6.1 s"),
             fontsize=11,color="#526b80")
    for a in ax:
        a.axvspan(3,7,color="#e9eff3",zorder=-2)
        a.axvline(6.1,lw=1.2,color="#899aab",ls=":",zorder=0)
        a.set_xlim(0,10.1)
        a.grid(axis="y",lw=.65,color="#ccd5dd",zorder=0)
        a.tick_params(length=0,colors="#4f6172",pad=6)
    a=ax[0]
    a.set_yscale("log")
    a.set_ylim(.9,65)
    a.set_yticks([1,2,5,10,20,50])
    a.yaxis.set_major_formatter(ScalarFormatter())
    a.minorticks_off()
    a.set_ylabel(label("条件数","Condition"),labelpad=10)
    a.plot(frame,chi("chi_pruned"),color=blue,lw=1.8,label=label("补点前","Before"))
    a.plot(frame,chi("chi_final"),color=green,lw=2.4,label=label("补点后","After"))
    a.axhline(1.5,color=amber,lw=1.1,ls="--",label=label("阈值 1.5","Threshold 1.5"))
    a.legend(ncol=1,frameon=False,loc="upper left",fontsize=10)
    ax[1].bar(frame,[int(r["fixed_used"]) for r in rows],width=.078,color=amber,zorder=3)
    ax[1].set_ylabel(label("固定帧点数","Fixed points"),labelpad=8)
    ax[1].set_ylim(0,1770)
    ax[1].set_yticks([0,500,1000,1500])
    for mode,color,name in [("baseline",blue,label("单帧模式","Single frame")),("lodestar",green,"LODESTAR")]:
        est=np.loadtxt(args.run/(mode+".tum"))
        assert np.allclose(est[:,0],truth[:,0],rtol=0,atol=1e-6)
        err=np.linalg.norm(est[:,1:4]-truth[:,1:4],axis=1)*1000
        ax[2].plot(t,err,lw=2.1,color=color,label="%s   RMSE %.2f mm"%(name,np.sqrt(np.mean(err**2))))
    ax[2].set_ylabel(label("位置误差 (mm)","Position error (mm)"))
    ax[2].set_xlabel(label("时间 (s)","Time (s)"),labelpad=9)
    ax[2].set_ylim(bottom=0)
    ax[2].set_xticks(range(11))
    ax[2].legend(frameon=False,loc="upper left",fontsize=10)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    fig.savefig(args.output,dpi=150,facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
