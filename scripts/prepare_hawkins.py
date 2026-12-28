#!/usr/bin/env python3
"""Recover the known damaged Hawkins v2.0 bag using original sensor data.

Only the two exact inputs listed in docs/hawkins.md are supported. No pose
or ground-truth data is used in recovery. Both input files remain read-only.
"""
import argparse
from collections import Counter
import hashlib
import heapq
import io
from pathlib import Path
import struct
import zlib

import numpy as np
from rosbags.rosbag1 import Reader, Writer
from rosbags.typesys import Stores, get_typestore

import replay
import vlp16

BAG_SHA = "3854349637d29cbbc6bf99aabef8e4a4ab9cda274dfdca3fb799140f1dd26e20"
PREFIX_BYTES = 160 * 1024**2
PREFIX_SHA = "c3a6551fbc7c2ddfbfe3b900555c250b07ee2b4e7243265823ff6bf4c5d6a6e7"
# The intact footer contains two connections and 1,389 chunk index entries.
INDEX_START = 1737987497
FIRST_GOOD_CHUNK = 40
TOTALS = Counter({1: 55957, 2: 2777})
PREFIX_COUNTS = Counter({1: 1600, 2: 80})
TOPICS = {1: ("/imu/data", "sensor_msgs/msg/Imu"),
          2: ("/velodyne_points", "sensor_msgs/msg/PointCloud2")}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def stamp(raw):
    sec, ns = struct.unpack_from("<II", raw, 4)
    require(0 < sec and ns < 10**9, "Invalid ROS Header.stamp")
    return sec * 10**9 + ns


def original_prefix(path):
    """Decode the verified ZIP prefix up to the last complete ROS bag record."""
    with path.open("rb") as f:
        raw = f.read(PREFIX_BYTES)
    require(hashlib.sha256(raw).hexdigest() == PREFIX_SHA, "Unexpected original ZIP prefix")
    # The first entry is an empty directory, the second is the deflated bag.
    i = raw.index(b"PK\x03\x04", 4)
    size, extra = struct.unpack_from("<HH", raw, i+26)
    require(raw[i+30:i+30+size].endswith(b".bag"), "Missing original .bag")
    bag = zlib.decompressobj(-15).decompress(raw[i+30+size+extra:], 384 * 1024**2)
    topics = {"imu/data": (1, "sensor_msgs/Imu"),
              "velodyne_packets": (2, "velodyne_msgs/VelodyneScan")}
    scans = 0
    for tag, msg in replay.stream_messages(io.BytesIO(bag), topics, partial=True):
        if tag == 2:
            converted = vlp16.cloud(msg, ros_driver=True)
            frame_end = 16 + replay.word(converted[12:16])
            # Match the cloud_node frame name and its zero-based sequence IDs.
            # The scan stamp remains the actual first firing packet timestamp.
            msg = (struct.pack("<I", scans) + converted[4:12] + struct.pack("<I", 8)
                   + b"velodyne" + converted[frame_end:])
            scans += 1
        yield tag, msg


def read_index(f):
    f.seek(INDEX_START)
    records = replay.records(f)
    for tag, (topic, msgtype) in TOPICS.items():
        h, payload = next(records)
        require(h[b"op"] == b"\x07" and replay.word(h[b"conn"]) == tag-1
                and h[b"topic"].decode() == topic
                and replay.fields(payload)[b"type"].decode() == msgtype.replace("/msg/", "/"),
                "Unexpected connection in bag footer")
    chunks = []
    for header, payload in records:
        require(header[b"op"] == b"\x06", "Expected CHUNK_INFO")
        offset, = struct.unpack("<Q", header[b"chunk_pos"])
        counts = Counter({conn+1: num for conn, num in struct.iter_unpack("<II", payload)})
        chunks.append((offset, counts))
    require(len(chunks) == 1389 and chunks[FIRST_GOOD_CHUNK][0] == 49698255,
            "Unexpected release chunk layout")
    require(sum((c for _, c in chunks[:FIRST_GOOD_CHUNK]), Counter()) == PREFIX_COUNTS,
            "Unexpected number of missing messages")
    require(sum((c for _, c in chunks), Counter()) == TOTALS, "Unexpected index totals")
    return chunks


def intact_messages(path):
    """Read only indexed, structurally complete chunks after the damaged region."""
    with path.open("rb") as f:
        chunks = read_index(f)
        for number, (offset, counts) in enumerate(chunks[FIRST_GOOD_CHUNK:], FIRST_GOOD_CHUNK):
            f.seek(offset)
            head, payload = next(replay.records(f))
            require(head[b"op"] == b"\x05" and b"\0"*4096 not in payload,
                    f"Corrupt or empty data in chunk {number}")
            got = Counter()
            for h, msg in replay.records(replay.unpack(head, payload)):
                require(h[b"op"] == b"\x02", f"Unexpected message in chunk {number}")
                tag = replay.word(h[b"conn"]) + 1
                got[tag] += 1
                yield tag, msg
            require(got == counts, f"Inconsistent message counts in chunk {number}")


def points(msg):
    # Both streams must have the same VLP-16 ROS1 PointCloud2 schema.
    require(msg[16:24] == b"velodyne" and msg[36:134] == vlp16._ROS_FIELDS,
            "Unexpected PointCloud2 fields or frame")
    total = replay.word(msg[28:32])
    require(len(msg) == 148 + total * 22, "Unexpected PointCloud2 size")
    return np.frombuffer(msg, dtype=vlp16._ROS_POINT, count=total, offset=147)


def check_cloud(a, b):
    pa, pb = points(a), points(b)
    require(len(pa) == len(pb) and len(pa) > 0, "Cloud size mismatch")
    for field in ("ring", "intensity"):
        require(np.array_equal(pa[field], pb[field]), f"Mismatch in {field}")
    dt = float(np.abs(pa["time"] - pb["time"]).max())
    dist = float(np.sqrt(sum((pa[k]-pb[k])**2 for k in "xyz")).max())
    require(dt < 1e-7 and dist < 1e-3, "Point geometry or relative timing mismatch")
    return len(pa), dt, dist


def recovered(bag, prefix):
    original = list(original_prefix(prefix))
    counts = Counter()
    overlap = {}
    for tag, msg in original:
        if counts[tag] < PREFIX_COUNTS[tag]:
            counts[tag] += 1
            yield tag, msg
        else:
            overlap[tag, stamp(msg)] = msg
    require(counts == PREFIX_COUNTS and len(overlap) > 0, "Incomplete original prefix")
    print("Restored from original packets and IMU:", dict(counts))
    checked = Counter()
    total_points = 0
    max_dt = max_dist = 0.
    for tag, msg in intact_messages(bag):
        if overlap:
            other = overlap.pop((tag, stamp(msg)), None)
            if other is not None:
                checked[tag] += 1
                if tag == 1:
                    require(msg == other, "IMU payload mismatch")
                else:
                    p, dt, d = check_cloud(msg, other)
                    total_points += p
                    max_dt, max_dist = max(max_dt, dt), max(max_dist, d)
                if not overlap:
                    print("Verified overlap:", dict(checked), total_points, "points",
                          f"max dt {max_dt:.3g} s, max distance {max_dist:.3g} m")
        if tag == 2:
            require(replay.word(msg[:4]) == counts[2], "Cloud sequence gap or duplication")
        counts[tag] += 1
        yield tag, msg
    require(not overlap and checked[1] and checked[2], "Incomplete overlap")
    require(counts == TOTALS, "Missing records")


def ordered(messages):
    """Replace wall-clock replay times with acquisition times, buffered for 1 s."""
    pending = []
    for i, (tag, msg) in enumerate(messages):
        ns = stamp(msg)
        heapq.heappush(pending, (ns, i, tag, msg))
        while pending and pending[0][0] <= ns - 10**9:
            yield heapq.heappop(pending)
    while pending:
        yield heapq.heappop(pending)


def write_bag(path, messages):
    store = get_typestore(Stores.ROS1_NOETIC)
    last, gaps = {}, Counter()
    count = Counter()
    previous = -1
    with Writer(path) as writer:
        conns = {t: writer.add_connection(topic, kind, typestore=store)
                 for t, (topic, kind) in TOPICS.items()}
        for ns, _, tag, msg in ordered(messages):
            require(ns >= previous and ns > last.get(tag, -1), "Non-monotonic clock")
            gaps[tag] = max(gaps[tag], ns - last.get(tag, ns))
            last[tag] = previous = ns
            writer.write(conns[tag], ns, msg)
            count[tag] += 1
    with Reader(path) as reader:
        indexed = {c.topic: c.msgcount for c in reader.connections}
        require(indexed == {TOPICS[t][0]: n for t, n in count.items()}, "Output index mismatch")
    print("Standard ROS1 bag:", indexed, "largest inter-message gaps (ns):", dict(gaps))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bag", type=Path, help="Unmodified long_corridor_lidar_imu.bag from release 2.0")
    p.add_argument("prefix", type=Path, help="Official ZIP or first 160 MiB of that ZIP")
    p.add_argument("output", type=Path, help="New ROS1 .bag path")
    args = p.parse_args()
    tmp = args.output.with_suffix(".bag.active")
    if args.output.suffix != ".bag" or args.output.exists() or tmp.exists():
        p.error("Choose an unused .bag path")
    digest = hashlib.sha256()
    with args.bag.open("rb") as f:
        for block in iter(lambda: f.read(2**20), b""):
            digest.update(block)
    require(digest.hexdigest() == BAG_SHA, "Not the known damaged release 2.0 file")
    args.output.parent.mkdir(exist_ok=True, parents=True)
    write_bag(tmp, recovered(args.bag, args.prefix))
    if args.output.exists():
        raise FileExistsError(args.output)
    tmp.rename(args.output)
    print("Saved", args.output)


if __name__ == "__main__":
    main()
