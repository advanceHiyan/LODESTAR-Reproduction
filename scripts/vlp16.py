"""Decode single-return VLP-16 VelodyneScan messages from ROS1.

Uses the nominal VLP16db calibration, firing offsets and ROS frame convention
from https://github.com/ros-drivers/velodyne/tree/master/velodyne_pointcloud .
The output is an unorganized, little-endian PointCloud2 wire message for
lodestar_replay. Keep the packet clock, not the bag's reception timestamp.
"""
import struct

import numpy as np


_SAMPLE = np.dtype([("range", "<u2"), ("intensity", "u1")])
_BLOCK = np.dtype([("bank", "<u2"), ("az", "<u2"), ("points", _SAMPLE, 32)])
_PACKET = np.dtype([("sec", "<u4"), ("nsec", "<u4"), ("blocks", _BLOCK, 12),
                    ("clock", "<u4"), ("return_mode", "u1"), ("model", "u1")])
_POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
                   ("time", "<u4"), ("ring", "<u2")])
_TYPES = {"x": 7, "y": 7, "z": 7, "intensity": 7, "time": 6, "ring": 4}
_FIELDS = b"".join(struct.pack("<I", len(name)) + name.encode("ascii") +
                   struct.pack("<IBI", _POINT.fields[name][1], kind, 1)
                   for name, kind in _TYPES.items())
_ROS_POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"),
                       ("ring", "<u2"), ("time", "<f4")])
_ROS_FIELDS = b"".join(struct.pack("<I", len(k)) + k.encode("ascii") +
                       struct.pack("<IBI", _ROS_POINT.fields[k][1], 4 if k == "ring" else 7, 1)
                       for k in _ROS_POINT.names)

# Two firings per block, in laser ID order. Exact integer nanosecond offsets.
_LASER = np.arange(32) % 16
_ELEV = np.where(_LASER % 2 == 0, _LASER - 15, _LASER)
_RING = (_ELEV + 15) // 2
_COS = np.cos(np.deg2rad(_ELEV))
_SIN = np.sin(np.deg2rad(_ELEV))
_FIRING = (np.arange(32) // 16) * 55296 + _LASER * 2304
_IN_PACKET = np.arange(12)[:, None] * 110592 + _FIRING


def cloud(raw, *, ros_driver=False):
    """Convert one serialized velodyne_msgs/VelodyneScan, preserving firing order."""
    if len(raw) < 20:
        raise ValueError("Truncated VelodyneScan header")
    start = 16 + struct.unpack_from("<I", raw, 12)[0]
    if start + 4 > len(raw):
        raise ValueError("Bad VelodyneScan frame ID length")
    count = struct.unpack_from("<I", raw, start)[0]
    if not 0 < count <= 1024 or len(raw) != start + 4 + count * _PACKET.itemsize:
        raise ValueError("Bad VelodyneScan packet count or payload size")
    packets = np.frombuffer(raw, dtype=_PACKET, count=count, offset=start+4)
    if (packets["model"] != 0x22).any() or not np.isin(packets["return_mode"], [0x37, 0x38]).all():
        raise ValueError("Expected VLP-16 strongest or last return, no dual returns")
    blocks = packets["blocks"]
    if (blocks["bank"] != 0xeeff).any() or (blocks["az"] >= 36000).any():
        raise ValueError("Invalid VLP-16 block header or azimuth")
    stamps = packets["sec"].astype(np.int64) * 10**9 + packets["nsec"]
    if ((packets["nsec"] >= 10**9).any() or (np.diff(stamps) < 0).any() or
            stamps[-1] - stamps[0] + _IN_PACKET[-1, -1] > 2**32 - 1):
        raise ValueError("Invalid VLP-16 packet timing")

    # Interpolate between encoder readings. For a ROS1 driver recording,
    # mirror its boundary rule: on a negative encoder step repeat the previous
    # increment, or drop that block when the first step already wraps.
    az = blocks["az"].astype(np.int32)
    change = np.diff(az, axis=1)
    step = change % 36000
    keep = blocks["points"]["range"] > 0
    if ros_driver:
        keep = (blocks["points"]["range"] >= 450)  # 0.90 m, in 2 mm bins
        for i, j in zip(*np.nonzero(change < 0)):
            if j == 0 or step[i, j-1] == 0:
                keep[i, j, :] = False
            else:
                step[i, j] = step[i, j-1]
    step = np.concatenate([step, step[:, -1:]], axis=1)
    if ros_driver:
        delay = (_LASER.astype(np.float32) * np.float32(2.304)
                 + (np.arange(32) // 16).astype(np.float32) * np.float32(55.296))
        frac = step[..., None].astype(np.float32) * delay / np.float32(110.592)
        angle = np.floor((az[..., None].astype(np.float32) + frac).astype(float) + .5)
    else:
        angle = np.floor(az[..., None] + step[..., None] * (_FIRING / 110592.) + .5)
    radians = (angle % 36000) * (np.pi / 18000.)
    samples = blocks["points"]
    distance = samples["range"] * .002
    horizontal = distance * _COS
    dtype, fields = (_ROS_POINT, _ROS_FIELDS) if ros_driver else (_POINT, _FIELDS)
    points = np.empty(distance.shape, dtype=dtype)
    points["x"] = horizontal * np.cos(radians)
    points["y"] = -horizontal * np.sin(radians)
    points["z"] = distance * _SIN
    points["intensity"] = samples["intensity"]
    points["ring"] = _RING
    offsets = (stamps - stamps[0])[:, None, None]
    if ros_driver:
        points["time"] = ((offsets * 1e-9).astype(np.float32)
                          + (_IN_PACKET * 1e-9).astype(np.float32))
    else:
        points["time"] = offsets + _IN_PACKET
    points = points[keep]
    # Stamp at the first packet even when a recording stamps its scan at the end.
    header = raw[:4] + raw[start+4:start+12] + raw[12:start]
    return (header + struct.pack("<III", 1, len(points), len(dtype.names)) + fields
            + struct.pack("<BIII", 0, dtype.itemsize, points.nbytes, points.nbytes)
            + points.tobytes() + b"\x01")
