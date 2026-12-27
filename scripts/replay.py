#!/usr/bin/env python3
"""Stream ROS1 bag v2 chunks into the common C++ engine without installing ROS."""
import argparse
import bz2
import io
from pathlib import Path
import struct
import subprocess
import sys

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


def messages(path, topics, partial):
    connections = {}
    with open(path, "rb") as f:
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
    return (" ".join(map(str, opt)) + "\n").encode("ascii")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--exe", required=True, type=Path, help="lodestar_replay executable")
    parser.add_argument("--config", default="subt_longcorridor", help="config stem or YAML path")
    parser.add_argument("--out", type=Path, required=True, help="prefix for .tum and .csv")
    parser.add_argument("--mode", default="lodestar",
                        choices="baseline vanilla_sw vanilla_schmidt da_askf da_de lodestar".split())
    parser.add_argument("--metric", choices=["position", "worst_block", "joint"], default="position")
    parser.add_argument("--normalize-rotation", action="store_true")
    parser.add_argument("--active", type=int, default=2)
    parser.add_argument("--fixed", type=int, default=2)
    parser.add_argument("--cdn-thres", type=float, default=1.5)
    parser.add_argument("--contrib-thres", type=float, default=.8191)
    parser.add_argument("--partial", action="store_true", help="allow a truncated last bag chunk")
    parser.add_argument("--limit", type=int, help="maximum scans, plus enough IMUs to close the last")
    parser.add_argument("--force", action="store_true", help="overwrite existing results")
    args = parser.parse_args()
    config = Path(args.config)
    if config.suffix != ".yaml":
        config = Path(__file__).resolve().parents[1] / "config" / (args.config+".yaml")
    c = yaml.safe_load(config.read_text(encoding="utf-8"))["lodestar"]
    sensor = "livox_ros_driver/CustomMsg" if c["preprocess"]["lidar_type"] == 4 else "sensor_msgs/PointCloud2"
    topics = {c["basic"]["imu_topic"].lstrip("/"): (1, "sensor_msgs/Imu"),
              c["basic"]["lid_topic"].lstrip("/"): (2, sensor)}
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
            for tag, raw in messages(args.bag, topics, args.partial):
                if tag == 2:
                    if args.limit and n >= args.limit:
                        break
                    n += 1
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
