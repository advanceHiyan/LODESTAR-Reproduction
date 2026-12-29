"""Run with python -B -m unittest discover -s tests from the repository root."""
import importlib.util
import argparse
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zipfile

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import replay
import vlp16


class HistoryTest(unittest.TestCase):
    def test_wire_compatibility(self):
        config = Path(__file__).resolve().parents[1]/"config/subt_longcorridor.yaml"
        cfg = yaml.safe_load(config.read_text(encoding="utf-8"))["lodestar"]
        args = argparse.Namespace(mode="lodestar", metric="position", normalize_rotation=False,
                                  active=2, fixed=2, cdn_thres=1.5, contrib_thres=.8191)
        parser = argparse.ArgumentParser()
        replay.history_arguments(parser)
        old = replay.settings(cfg, args)
        self.assertTrue(old.startswith(b"LOD1 "))
        parser.parse_args([], namespace=args)
        self.assertEqual(old, replay.settings(cfg, args))
        parser.parse_args(["--history-policy", "disjoint", "--phase", "3", "--audit-history"],
                          namespace=args)
        self.assertEqual(b"LOD2"+old[4:-1]+b" disjoint 3 1\n", replay.settings(cfg, args))

    @unittest.skipUnless(importlib.util.find_spec("evo"), "requires evo")
    def test_history_audit(self):
        import audit_history as audit
        self.assertEqual(len(audit.cases()), 23)
        self.assertEqual(len(audit.cases(True)), 15)
        with tempfile.TemporaryDirectory() as directory:
            f = Path(directory)/"ledger.csv"
            f.write_text("stage,active_used,fixed_used,current_used,active_reused,fixed_reused,"
                         "max_uses,oldest_s,current_weight,active_weight,fixed_weight,"
                         "position_trace,active_delta_m,fixed_delta_m,fixed_trace_drop,chi_pruned,chi_final\n"
                         "updated,0,0,1,0,0,1,0,0.5,0,0,1,0,0,0,1,1\n"
                         "updated,0,1,1,0,1,2,10,0.5,0,0.1666667,1,0,0.02,0.4,3,2\n")
            d = audit.diagnostics(f)
            row = audit.summarize({"run": "sample"}, d, ["--history-policy", "tempered"])
            self.assertEqual(row["distinct_rows"], 2)
            self.assertAlmostEqual(row["fixed_median_m"], .02)
            self.assertEqual(list(audit.age_groups("sample", d))[0]["oldest_from_s"], 10)
            with self.assertRaises(ValueError):
                audit.summarize({"run": "sample"}, d, ["--history-policy", "once"])
            d["fixed_weight"][1] = 1.5
            with self.assertRaises(ValueError):
                audit.summarize({"run": "sample"}, d, ["--history-policy", "tempered"])


def header(ns, frame=b"velodyne"):
    sec, nsec = divmod(ns, 10**9)
    return struct.pack("<IIII", 7, sec, nsec, len(frame)) + frame


def imu(ns, gz=0.0):
    return header(ns, b"imu") + bytes(104) + struct.pack("<3d", 0, 0, gz) + bytes(72) + \
        struct.pack("<3d", 0., 0., 9.81) + bytes(72)


def scan(model=0x22, mode=0x37, distance=1000, az=0):
    # Assemble from the wire spec, independent of the decoder's NumPy types.
    payload = header(2_000_000_000) + struct.pack("<I", 2)
    for n in range(2):
        payload += struct.pack("<II", 2, n*1327104)
        for i in range(12):
            payload += struct.pack("<HH", 0xeeff, (az+i*40) % 36000)
            payload += struct.pack("<HB", distance, 23)*32
        payload += struct.pack("<IBB", 0, mode, model)
    return payload


class PacketTest(unittest.TestCase):
    def test_coordinates_firing_and_ring(self):
        msg = vlp16.cloud(scan())
        count = struct.unpack_from("<I", msg, 28)[0]
        self.assertEqual(count, 2*12*32)
        start = len(msg)-1-22*count
        x, y, z, intensity, ns, ring = struct.unpack_from("<ffffIH", msg, start)
        np.testing.assert_allclose([x, y, z], [2*np.cos(np.pi/12), 0, -2*np.sin(np.pi/12)], atol=1e-6)
        self.assertEqual((intensity, ns, ring), (23., 0, 0))
        for i, ts in [(1, 2304), (16, 55296), (32, 110592), (384, 1327104)]:
            self.assertEqual(struct.unpack_from("<I", msg, start+22*i+16)[0], ts)
        self.assertEqual(struct.unpack_from("<H", msg, start+22+20)[0], 8)
        self.assertLess(struct.unpack_from("<f", msg, start+22*16+4)[0], 0)

    def test_driver_layout_range_and_wrap(self):
        raw = vlp16.cloud(scan(distance=449), ros_driver=True)
        self.assertEqual(struct.unpack_from("<I", raw, 28)[0], 0)
        raw = vlp16.cloud(scan(az=35990, distance=450), ros_driver=True)
        self.assertEqual(struct.unpack_from("<I", raw, 28)[0], 2*11*32)
        self.assertEqual(struct.unpack_from("<H", raw, 147+16)[0], 0)
        self.assertAlmostEqual(struct.unpack_from("<f", raw, 147+18)[0], .000110592, places=9)

    def test_unsupported_packet(self):
        for bad in [scan(mode=0x39), scan(model=0x21), scan()[:-1], b""]:
            with self.assertRaises(ValueError):
                vlp16.cloud(bad)
        with self.assertRaises(ValueError):
            replay.inputs({"preprocess": {"lidar_type": 4}, "basic": {"lid_topic": "/x"}}, "/y")

    def test_quiet_window(self):
        samples = [(1, imu(j*10_000_000, gz=.5 if j<50 else 0.)) for j in range(101)]
        sent = list(replay.wait_still(iter(samples + [(2, header(1_100_000_000))])))
        self.assertEqual(len(sent), 52)
        self.assertEqual(sent[0], samples[50])
        self.assertEqual(sent[-1][0], 2)
        with self.assertRaises(ValueError):
            list(replay.wait_still(iter(samples[:80])))

    def test_multiple_bags_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"ambiguous.zip"
            with zipfile.ZipFile(path, "w") as z:
                z.writestr("one.bag", b"")
                z.writestr("two.bag", b"")
            with self.assertRaises(ValueError):
                list(replay.messages(path, {}))


@unittest.skipUnless(importlib.util.find_spec("rosbags"), "requires rosbags")
class RoundTripTest(unittest.TestCase):
    def test_reindex_and_stream(self):
        import prepare_hawkins as h
        msg = vlp16.cloud(scan(), ros_driver=True)
        self.assertEqual(h.check_cloud(msg, msg), (768, 0, 0))
        messages = [(1, imu(2_005_000_000)), (2, msg), (1, imu(2_010_000_000))]
        topics = {"imu/data": (1, "sensor_msgs/Imu"), "velodyne_points": (2, "sensor_msgs/PointCloud2")}
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory)/"test.bag"
            h.write_bag(bag, messages)
            ordered = [messages[1], messages[0], messages[2]]
            self.assertEqual(list(replay.messages(bag, topics)), ordered)
            with zipfile.ZipFile(bag.with_suffix(".zip"), "w", zipfile.ZIP_DEFLATED) as z:
                z.write(bag, "nested/test.bag")
            self.assertEqual(list(replay.messages(bag.with_suffix(".zip"), topics)), ordered)
        with self.assertRaises(ValueError):
            list(h.original_prefix(Path(__file__)))


@unittest.skipUnless(importlib.util.find_spec("evo"), "requires evo")
class MetricsTest(unittest.TestCase):
    def test_ros_track_without_estimator_csv(self):
        import evaluate_hawkins as ev
        ref = np.zeros((5, 8))
        ref[:, 0] = np.arange(5)
        ref[:, 1:4] = [[0,0,0], [1,0,0], [0,1,0], [0,0,1], [1,1,1]]
        ref[:, -1] = 1
        with tempfile.TemporaryDirectory() as directory:
            raw = Path(directory)/"fastlio.tum"
            local = Path(directory)/"lodestar.tum"
            np.savetxt(raw, ref[1:])
            np.savetxt(local, ref)
            local.with_suffix(".csv").write_text(
                "time,stage,fixed_used\n"+"".join(f"{i},updated,0\n" for i in range(5)))
            rows, _ = ev.score(ref, [local], [raw])
            self.assertEqual([r["matched"] for r in rows], [5, 4])
            self.assertEqual([r["common_matched"] for r in rows], [4, 4])
            self.assertNotIn("fixed_frames", rows[1])
            with self.assertRaises(FileNotFoundError):
                ev.score(ref, [raw])
            with self.assertRaises(ValueError):
                ev.score(ref, [local], [local])

    def test_pose_alignment_without_scale_fit(self):
        import evaluate_hawkins as ev
        ref = np.zeros((5, 8))
        ref[:, 0] = np.arange(5)
        ref[:, 1:4] = [[0,0,0], [1,0,0], [0,1,0], [0,0,1], [1,1,1]]
        ref[:, -1] = 1
        est = ref.copy()
        est[:, 1:4] = ref[:, 1:4] @ np.array([[0,-1,0], [1,0,0], [0,0,1]]) + 10
        est[0, 0] += .011
        est[1:, 0] += .002
        _, _, err = ev.align(ref, est)
        self.assertEqual(len(err), 4)
        self.assertLess(np.max(err), 1e-9)
        est[:, 1:4] *= 2
        self.assertGreater(ev.align(ref, est)[-1].mean(), .4)


if __name__ == "__main__":
    unittest.main()
