#!/usr/bin/env python3
"""Stream ROS1 bag v2 chunks into the common C++ engine without installing ROS."""
import argparse
import bz2
from collections import deque
import io
from pathlib import Path
import struct
import subprocess
import sys
import zipfile

import yaml


def word(blob):
    return struct.unpack("<I", blob)[0]


def fields(buf):
    d = {}
    pos = 0
    while pos < len(buf):
        n = word(buf[pos:pos+4])
        pos += 4
        if not n or n > len(buf) - pos:
            raise ValueError("bad bag field length")
        key, val = buf[pos:pos+n].split(b"=", 1)
        d[key] = val
        pos += n
    return d


def records(f, partial=False):
    def read(n):
        if n > (512 << 20):
            raise ValueError("record exceeds 512 MiB")
        b = f.read(n)
        if len(b) != n:
            raise EOFError("incomplete bag record")
        return b
    while True:
        first = f.read(4)
        if not first:
            return
        try:
            if len(first) != 4:
                raise EOFError("partial header length")
            header = fields(read(word(first)))
            payload = read(word(read(4)))
        except EOFError:
            if not partial:
                raise
            print("Ignoring incomplete trailing record", file=sys.stderr)
            return
        yield header, payload


def unpack(header, payload):
    compression = header[b"compression"]
    size = word(header[b"size"])
    if size > (512 << 20):
        raise ValueError("chunk exceeds 512 MiB")
    if compression == b"bz2":
        payload = bz2.BZ2Decompressor().decompress(payload, max_length=size+1)
    elif compression == b"lz4":
        try:
            import lz4.frame
            payload = lz4.frame.decompress(payload)
        except ImportError:
            import roslz4
            payload = roslz4.decompress(payload)
    elif compression != b"none":
        raise ValueError("unsupported compression %r" % compression)
    if len(payload) != size:
        raise ValueError("bad chunk length")
    return io.BytesIO(payload)


def stream_messages(f, topics, partial=False):
    connections = {}
    if f.readline(32) != b"#ROSBAG V2.0\n":
        raise ValueError("requires ROS1 bag v2")
    for h, data in records(f, partial):
        if h[b"op"] != b"\x05":
            continue
        for rec, raw in records(unpack(h, data)):
            op = rec[b"op"]
            if op == b"\x07":
                topic = rec[b"topic"].decode().lstrip("/")
                if topic in topics:
                    tag, expected = topics[topic]
                    actual = fields(raw)[b"type"].decode()
                    if actual != expected:
                        raise ValueError("%s carries %s, expected %s" % (topic, actual, expected))
                    connections[rec[b"conn"]] = tag
            elif op == b"\x02" and rec[b"conn"] in connections:
                yield connections[rec[b"conn"]], raw


def messages(path, topics, partial=False):
    if Path(path).suffix.lower() == ".zip":
        if partial:
            raise ValueError("--partial is only available for unarchived bag fragments")
        with zipfile.ZipFile(path) as archive:
            bags = [i for i in archive.infolist() if i.filename.lower().endswith(".bag")]
            if len(bags) != 1:
                raise ValueError("Expected exactly one .bag in the ZIP")
            with archive.open(bags[0]) as f:
                yield from stream_messages(f, topics)
    else:
        with open(path, "rb") as f:
            yield from stream_messages(f, topics, partial)


def inputs(c, vlp16_packets=None):
    prep = c["preprocess"]
    sensor = "livox_ros_driver/CustomMsg" if prep["lidar_type"] == 4 else "sensor_msgs/PointCloud2"
    topic = c["basic"]["lid_topic"]
    convert = None
    if vlp16_packets is not None:
        if prep["lidar_type"] != 1 or prep["scan_line"] != 16:
            raise ValueError("--vlp16-packets requires a Velodyne 16-channel configuration")
        from vlp16 import cloud
        topic, sensor, convert = vlp16_packets, "velodyne_msgs/VelodyneScan", cloud
        prep["timestamp_unit"] = 3  # cloud() supplies uint32 relative nanoseconds
    topics = {c["basic"]["imu_topic"].lstrip("/"): (1, "sensor_msgs/Imu"),
              topic.lstrip("/"): (2, sensor)}
    return topics, convert


def wait_still(source):
    """Optional experiment: delay initialization until a quiet IMU window.

    This check uses SI units, the sensor clock and no trajectory references.
    It cannot distinguish stationary from constant-velocity straight motion.
    """
    import numpy as np
    window = deque()
    start = None
    ready_time = None
    for tag, raw in source:
        sec, ns, name_len = struct.unpack_from("<III", raw, 4)
        t = sec * 10**9 + ns
        if start is None:
            start = t
        if ready_time is not None:
            if tag == 1 or t >= ready_time:
                yield tag, raw
            continue
        if tag != 1:
            continue
        gyro = struct.unpack_from("<3d", raw, 16 + name_len + 104)
        acc = struct.unpack_from("<3d", raw, 16 + name_len + 200)
        if window and not 0 < t - window[-1][0] <= 20_000_000:
            window.clear()
        if not np.linalg.norm(gyro) <= .05 or not np.all(np.isfinite(acc)):
            window.clear()
            continue
        window.append((t, acc, raw))
        while len(window) > 1 and t-window[1][0] >= 500_000_000:
            window.popleft()
        if t - window[0][0] < 500_000_000:
            continue
        a = np.array([sample[1] for sample in window])
        if abs(np.linalg.norm(a.mean(axis=0)) - 9.81) > .5 or np.linalg.norm(a.std(axis=0)) > .30:
            continue
        ready_time = t
        print(f"Quiet IMU window detected at {t/1e9:.6f} (+{(t-start)/1e9:.3f} s), "
              f"forwarding {len(window)} IMUs and subsequent scans.", file=sys.stderr)
        for _, _, imu in window:
            yield 1, imu
        window.clear()
    if ready_time is None:
        raise ValueError("No quiet 0.5 s IMU window found, cannot initialize with --wait-still")


def history_arguments(parser):
    parser.add_argument("--history-policy", choices=["repeat", "once", "disjoint", "tempered"],
                        default="repeat", help="cached observation handling (repeat reproduces the prior implementation)")
    parser.add_argument("--phase", type=int, default=0, help="disjoint group offset for sensitivity tests")
    parser.add_argument("--audit-history", action="store_true", help="compare nested row sets at the last linearization")


def settings(c, args):
    p, m, l = c["preprocess"], c["mapping"], c["lio"]
    if c["basic"]["extrinsic_cali"]:
        raise ValueError("The paper assumes known extrinsics")
    if len(l["extrinsic_T"]) != 3 or len(l["extrinsic_R"]) != 9:
        raise ValueError("Need 3 translation and 9 rotation coefficients")
    opt = ["LOD1", args.mode, args.metric, int(args.normalize_rotation),
           args.active, args.fixed, args.cdn_thres, args.contrib_thres,
           l["max_iteration"], l["laser_point_cov"], l["gyr_cov"], l["acc_cov"],
           l["b_gyr_cov"], l["b_acc_cov"], p["lidar_type"], p["scan_line"],
           p["point_filter_num"], p["timestamp_unit"], p["imu_init_num"], p["scan_rate"],
           p["blind_dist"], p["voxel_resol"], m["map_box_length"], m["lidar_range"],
           *l["extrinsic_T"], *l["extrinsic_R"]]
    history = getattr(args, "history_policy", "repeat")
    phase = getattr(args, "phase", 0)
    audit = getattr(args, "audit_history", False)
    if history != "repeat" or phase or audit:
        opt[0] = "LOD2"
        opt.extend([history, phase, int(audit)])
    return (" ".join(map(str, opt)) + "\n").encode("ascii")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="ROS1 .bag or ZIP containing one .bag")
    parser.add_argument("--exe", required=True, type=Path, help="lodestar_replay executable")
    parser.add_argument("--config", default="subt_longcorridor", help="config stem or YAML path")
    parser.add_argument("--out", type=Path, required=True, help="prefix for .tum and .csv")
    parser.add_argument("--mode", default="lodestar",
                        choices="baseline vanilla_sw vanilla_schmidt da_askf da_de lodestar".split())
    parser.add_argument("--metric", choices=["position", "worst_block", "joint"], default="position")
    parser.add_argument("--normalize-rotation", action="store_true")
    history_arguments(parser)
    parser.add_argument("--active", type=int, default=2)
    parser.add_argument("--fixed", type=int, default=2)
    parser.add_argument("--cdn-thres", type=float, default=1.5)
    parser.add_argument("--contrib-thres", type=float, default=.8191)
    parser.add_argument("--partial", action="store_true", help="allow a truncated last bag chunk")
    parser.add_argument("--vlp16-packets", nargs="?", const="/velodyne_packets", metavar="TOPIC",
                        help="decode raw single-return VLP-16 scans (default /velodyne_packets)")
    parser.add_argument("--wait-still", action="store_true",
                        help="optional diagnostic run using a quiet IMU window (requires SI units)")
    parser.add_argument("--limit", type=int, help="maximum scans, plus enough IMUs to close the last")
    parser.add_argument("--force", action="store_true", help="overwrite existing results")
    args = parser.parse_args()
    config = Path(args.config)
    if config.suffix != ".yaml":
        config = Path(__file__).resolve().parents[1] / "config" / (args.config+".yaml")
    c = yaml.safe_load(config.read_text(encoding="utf-8"))["lodestar"]
    topics, convert = inputs(c, args.vlp16_packets)
    cfg = settings(c, args)
    if not args.bag.is_file():
        parser.error("missing bag")
    if not args.force and any(Path(str(args.out)+s).exists() for s in (".tum", ".csv")):
        parser.error("output exists. Choose a new prefix or specify --force")
    args.out.parent.mkdir(exist_ok=True, parents=True)
    n = 0
    with subprocess.Popen([str(args.exe.resolve()), str(args.out)], stdin=subprocess.PIPE) as proc:
        try:
            proc.stdin.write(cfg)
            source = messages(args.bag, topics, args.partial)
            if args.wait_still:
                source = wait_still(source)
            for tag, raw in source:
                if tag == 2:
                    if args.limit and n >= args.limit:
                        break
                    n += 1
                    if convert is not None:
                        raw = convert(raw)
                proc.stdin.write(struct.pack("<BI", tag, len(raw)))
                proc.stdin.write(raw)
            proc.stdin.write(b"\x00")
            proc.stdin.close()
        except BrokenPipeError:
            pass
        finally:
            if not proc.stdin.closed:
                try:
                    proc.stdin.close()
                except BrokenPipeError:
                    pass
        return proc.wait()


if __name__ == "__main__":
    sys.exit(main())
