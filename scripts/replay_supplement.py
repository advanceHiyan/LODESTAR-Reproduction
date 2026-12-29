#!/usr/bin/env python3
"""Replay the recovered Hawkins bag on the supplied FAST-LIO2 ROS1 node.

Run on an isolated ROS master after sourcing the catkin workspace containing
the paper's baseline package. No ground truth is read by the ROS processes.
"""
import argparse
import contextlib
from pathlib import Path
import signal
import struct
import subprocess
import time

import rosbag
import rospy
import yaml
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField


def final_echo(msg):
    """Offset in ns of the last retained echo on the recovered VLP-16 stream."""
    field = next(f for f in msg.fields if f.name == "time")
    if msg.height != 1 or not msg.width or field.datatype != PointField.FLOAT32:
        raise ValueError("Expected a single row of VLP-16 points with float time")
    offset = (msg.width-1)*msg.point_step + field.offset
    seconds, = struct.unpack_from(">f" if msg.is_bigendian else "<f", msg.data, offset)
    if not .05 < seconds < .11:
        raise ValueError("Expected Hawkins point offsets in seconds")
    return round(seconds*1e9)


def wait_for(ready, nodes, timeout):
    end = time.monotonic() + timeout
    while not ready():
        if rospy.is_shutdown() or any(p.poll() is not None for p in nodes):
            raise RuntimeError("An estimator or the ROS master stopped")
        if time.monotonic() >= end:
            raise TimeoutError("Timed out waiting for FAST-LIO2")
        time.sleep(.01)


def stop(node):
    if node.poll() is None:
        node.send_signal(signal.SIGINT)
        try:
            node.wait(timeout=5)
        except subprocess.TimeoutExpired:
            node.terminate()
            node.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--out", type=Path, required=True, help="new output directory")
    parser.add_argument("--with-lodestar", action="store_true",
                        help="also run this repository's ROS1 node on the same messages")
    args = parser.parse_args()
    if not args.bag.is_file():
        parser.error("missing input bag")
    inputs = {"/imu/data": 55957, "/velodyne_points": 2777}
    with rosbag.Bag(str(args.bag), "r") as bag:
        if any(bag.get_message_count([k]) != n for k, n in inputs.items()):
            parser.error("expected the complete recovered Hawkins LiDAR/IMU bag")
    defaults = yaml.safe_load(subprocess.check_output(
        ["roslaunch", "--dump-params", "baseline", "subt_longcorridor.launch"]))
    if defaults.get("/preprocess/timestamp_unit") != 3:
        raise ValueError("Expected the supplied nanosecond configuration")
    args.out.mkdir(parents=True, exist_ok=False)
    rospy.init_node("hawkins_test", anonymous=True)
    root = rospy.get_name()
    # None requests synchronous rospy publication. Noetic warns about it,
    # but the sender must wait for TCP writes rather than losing queued scans.
    publishers = {"/imu/data": rospy.Publisher(root+"/imu", Imu, queue_size=None),
                  "/velodyne_points": rospy.Publisher(root+"/lidar", PointCloud2, queue_size=None)}
    counts = {topic: 0 for topic in publishers}
    lidar_stamps = []
    echo_stamps = []
    nodes, subscribers, tracks = [], [], {}
    skipped = {"fastlio_yaml": 4, "fastlio_seconds": 3}
    with contextlib.ExitStack() as stack:
        def start(label, package, exe, odom):
            ns = root + "/" + label
            tracks[label] = []
            subscribers.append(rospy.Subscriber(ns+"/odom", Odometry, tracks[label].append,
                                                queue_size=4096, tcp_nodelay=True))
            stream = stack.enter_context((args.out/(label+".log")).open("x"))
            other_topics = ("/tf", "/localizability", "/cloud_registered", "/cloud_registered_body",
                            "/cloud_effected", "/Laser_map", "/path", "/calc_time")
            node = subprocess.Popen(
                ["rosrun", package, exe, "__ns:="+ns, "__name:=mapping",
                 odom+":="+ns+"/odom", "/velodyne_points:="+root+"/lidar",
                 "/imu/data:="+root+"/imu", *(t+":="+ns+t for t in other_topics)],
                stdout=stream, stderr=subprocess.STDOUT)
            stack.callback(stop, node)
            nodes.append(node)

        for label, unit in (("fastlio_yaml", 3), ("fastlio_seconds", 0)):
            ns = root + "/" + label
            for key, val in defaults.items():
                rospy.set_param(ns+key, unit if key == "/preprocess/timestamp_unit" else val)
            stack.callback(rospy.delete_param, ns)
            start(label, "baseline", "fastlio_mapping", "/Odometry")

        if args.with_lodestar:
            if rospy.has_param("/lodestar"):
                raise RuntimeError("Please use a fresh isolated ROS master")
            params = yaml.safe_load(subprocess.check_output(
                ["roslaunch", "--dump-params", "lodestar", "run.launch", "config_file:=subt_longcorridor"]))
            if not params or any(not k.startswith("/lodestar/") for k in params):
                raise ValueError("Unexpected LODESTAR launch parameters")
            for key, val in params.items():
                rospy.set_param(key, val)
            stack.callback(rospy.delete_param, "/lodestar")
            skipped["lodestar_ros"] = 2  # This implementation publishes the map seed.
            start("lodestar_ros", "lodestar", "lodestar_node", "/odometry")

        wait_for(lambda: all(p.get_num_connections() == len(nodes) for p in publishers.values())
                 and all(s.get_num_connections() == 1 for s in subscribers), nodes, 45)
        # Synchronous publication plus a bounded backlog. Never drop a scan
        # because one of the estimators runs more slowly than real time.
        with rosbag.Bag(str(args.bag), "r") as bag:
            for topic, msg, _ in bag.read_messages(topics=list(publishers)):
                publishers[topic].publish(msg)
                counts[topic] += 1
                if topic == "/velodyne_points":
                    lidar_stamps.append(msg.header.stamp.to_nsec())
                    echo_stamps.append(lidar_stamps[-1] + final_echo(msg))
                    n = counts[topic]
                    wait_for(lambda: min(map(len, tracks.values())) >= n-12, nodes, 30)
                    if n % 500 == 0:
                        print(n, {k: len(v) for k, v in tracks.items()}, flush=True)
        if counts != inputs:
            raise RuntimeError(f"Incomplete replay: {counts}")
        # Specific to Hawkins. One time-origin group, one or two initialization
        # groups, one map seed. The unmodified node does not publish the seed.
        wait_for(lambda: all(len(t) >= len(lidar_stamps)-skipped[k]
                             for k, t in tracks.items()), nodes, 30)
        print("Sent", counts, flush=True)
        for label, track in tracks.items():
            stamps = [o.header.stamp.to_nsec() for o in track]
            expected = lidar_stamps if label == "fastlio_yaml" else echo_stamps
            expected = expected[skipped[label]:]
            if len(expected) != len(stamps):
                raise ValueError(f"Unexpected pose count in {label}")
            # FAST-LIO2 converts between floating-point seconds and ROS time.
            if any(abs(t-h) > 1000 for t, h in zip(stamps, expected)):
                raise ValueError(f"Unexpected end-of-scan time in {label}")
            gaps = [y-x for x, y in zip(stamps, stamps[1:])]
            if not gaps or min(gaps) <= 0 or max(gaps) > 150_000_000:
                raise ValueError(f"Unexpected pose gap in {label}")
            with (args.out/(label+".tum")).open("x") as f:
                for t, msg in zip(stamps, track):
                    p, q = msg.pose.pose.position, msg.pose.pose.orientation
                    xyzq = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
                    f.write(f"{t//10**9}.{t%10**9:09d} "+" ".join(f"{x:.12f}" for x in xyzq)+"\n")
            print(label, len(track), "poses, largest gap (ns)", max(gaps), flush=True)


if __name__ == "__main__":
    main()
