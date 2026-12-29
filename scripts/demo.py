#!/usr/bin/env python3
"""Deterministic moving synthetic rig. No ROS or external dataset needed."""
import argparse
import csv
from pathlib import Path
import struct
import subprocess
import numpy as np
import yaml
from replay import history_arguments, settings

EPOCH = 1000.
HZ = 10
N = 100


def motion(t):
    # Smooth acceleration after a 1 s stationary lead-in. World x is the corridor axis.
    t = np.maximum(t - 1., 0.)
    x = .20 * (t - np.sin(t))
    y = .10 * (1. - np.cos(t))
    yaw = .10 * (1. - np.cos(.8*t))
    return x, y, yaw


def string(s):
    return struct.pack("<I", len(s)) + s


def header(i, t):
    secs, nanos = divmod(round(t*1e9), 10**9)
    return struct.pack("<III", i, int(EPOCH)+secs, nanos) + string(b"sensor")


def imu(i):
    t = i / 200.
    u = t - 1.
    ax, ay, omega = 0., 0., 0.
    if u > 0:
        ax, ay, omega = .2*np.sin(u), .1*np.cos(u), .08*np.sin(.8*u)
    yaw = motion(t)[2]
    c, s = np.cos(yaw), np.sin(yaw)
    acc = [c*ax+s*ay, -s*ax+c*ay, 9.81]
    return (header(i,t) + struct.pack("<4d",0,0,0,1) + bytes(72) +
            struct.pack("<3d",0,0,omega) + bytes(72) + struct.pack("<3d",*acc) + bytes(72))


def patches():
    grid = np.arange(-7, 8) * .34
    u, v = np.meshgrid(grid, grid)
    faces = []
    for axis in range(3):
        for sign in [-1, 1]:
            p = np.empty((u.size,3))
            p[:,axis] = sign*4.
            p[:,(axis+1)%3] = u.flatten()
            p[:,(axis+2)%3] = v.flatten()
            faces.append(p)
    return np.vstack(faces)


def cloud(i, world, rng, extrinsic):
    # Lose end walls for 4 s. A scan with no returns tests pure IMU fallback.
    if 30 <= i < 70:
        world = world[len(world)//3:]
    if i == 60:
        world = world[:0]
    world = rng.permutation(world)
    ns = np.linspace(0, 99999000, len(world)).astype("<u4")
    x, y, yaw = motion(i/HZ + ns*1e-9)
    dx, dy = world[:,0]-x, world[:,1]-y
    c, s = np.cos(yaw), np.sin(yaw)
    body = np.column_stack((c*dx+s*dy, -s*dx+c*dy, world[:,2]))
    lidar = body - extrinsic + rng.normal(0,.003,body.shape)
    # Use uint32 nanosecond offsets, matching the supplied SubT timestamp_unit.
    fields = [(b"x",0,7),(b"y",4,7),(b"z",8,7),(b"intensity",12,7),(b"time",16,6)]
    desc = b"".join(string(name)+struct.pack("<IBI",off,kind,1) for name,off,kind in fields)
    pts = np.zeros(len(world), dtype=[("p","<f4",(3,)), ("i","<f4"), ("t","<u4")])
    pts["p"], pts["i"], pts["t"] = lidar, 1., ns
    return (header(i,i/HZ) + struct.pack("<III",1,len(world),len(fields)) + desc
            + struct.pack("<BIII",0,20,pts.nbytes,pts.nbytes) + pts.tobytes() + b"\x01")


def packets(world, ext):
    rng = np.random.default_rng(3634906)
    for k in range(N*20+1):
        yield k, 1, imu(k)
        if k%20 == 0 and k:
            yield k, 2, cloud(k//20-1,world,rng,ext)


def write_bag(path, world, ext, conf):
    import rosbag
    import rospy
    from sensor_msgs.msg import Imu, PointCloud2

    with rosbag.Bag(str(path), "w") as bag:
        for k, tag, raw in packets(world,ext):
            msg = Imu() if tag == 1 else PointCloud2()
            topic = conf["basic"]["imu_topic" if tag == 1 else "lid_topic"]
            bag.write(topic,msg.deserialize(raw),rospy.Time.from_sec(EPOCH+k/200.))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True, help="new output directory")
    parser.add_argument("--all", action="store_true", help="include four ablations")
    parser.add_argument("--normalize-rotation", action="store_true")
    history_arguments(parser)
    parser.add_argument("--rosbag", action="store_true", help="also save demo.bag (requires ROS1 Python)")
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    cfg = Path(__file__).resolve().parents[1]/"config"/"subt_handheld.yaml"
    conf = yaml.safe_load(cfg.read_text(encoding="utf-8"))["lodestar"]
    assert np.allclose(np.array(conf["lio"]["extrinsic_R"]).reshape(3,3),np.eye(3))
    ext = np.array(conf["lio"]["extrinsic_T"])
    world = patches()
    if args.rosbag:
        write_bag(args.out/"demo.bag",world,ext,conf)
    modes = ["baseline", "lodestar"]
    if args.all:
        modes[1:1] = ["vanilla_sw", "vanilla_schmidt", "da_askf", "da_de"]
    summary = []
    for mode in modes:
        prefix = args.out / mode
        options = argparse.Namespace(mode=mode,metric="position",normalize_rotation=args.normalize_rotation,
                                     active=2,fixed=2,cdn_thres=1.5,contrib_thres=.8191,
                                     history_policy=args.history_policy, audit_history=args.audit_history,
                                     phase=0 if mode in ("baseline","da_de") else args.phase)
        with subprocess.Popen([str(args.exe.resolve()),str(prefix)],stdin=subprocess.PIPE) as proc:
            def send(tag, raw):
                proc.stdin.write(struct.pack("<BI",tag,len(raw)) + raw)
            proc.stdin.write(settings(conf, options))
            for _, tag, raw in packets(world,ext):
                send(tag,raw)
            proc.stdin.write(b"\0")
            proc.stdin.close()
            if proc.wait():
                raise SystemExit("demo failed")
        result = np.loadtxt(prefix.with_suffix(".tum"))
        x,y,yaw = motion(result[:,0]-EPOCH)
        gt = np.zeros_like(result)
        gt[:,0],gt[:,1],gt[:,2],gt[:,6],gt[:,7] = result[:,0],x,y,np.sin(yaw/2),np.cos(yaw/2)
        if mode=="baseline":
            np.savetxt(args.out/"truth.tum", gt, fmt="%.9f")
        errors = np.linalg.norm(result[:,1:4]-gt[:,1:4],axis=1)
        angles = 2*np.arccos(np.clip(abs(np.sum(result[:,4:]*gt[:,4:],axis=1)),0,1))
        with prefix.with_suffix(".csv").open() as f:
            rows = list(csv.DictReader(f))
        used = sum(int(r["fixed_used"])>0 for r in rows)
        summary.append([mode, len(result), np.sqrt(np.mean(errors**2)), errors.max(),
                        np.degrees(np.sqrt(np.mean(angles**2))), used])
        print("%s  position RMSE %.6f m, max %.6f m, orientation RMSE %.4f deg, compensated %d" %
              (mode, np.sqrt(np.mean(errors**2)), errors.max(), np.degrees(np.sqrt(np.mean(angles**2))), used))
        if (len(rows)!=N or len(result)!=N-2 or not np.isfinite(result).all() or
                [r["stage"] for r in rows[:3]]!=["time_origin","initialized","seed"] or
                rows[60]["stage"]!="imu_only" or rows[61]["stage"]!="updated" or
                (mode in ("baseline", "lodestar") and errors.max()>.15) or
                (mode=="lodestar" and args.history_policy=="repeat" and not used)):
            raise SystemExit("kinematic regression failed")
    with (args.out/"metrics.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["mode", "poses", "rmse_m", "max_m", "rot_rmse_deg", "frames_with_fixed"])
        w.writerows(summary)


if __name__ == "__main__":
    main()
