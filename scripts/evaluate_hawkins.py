#!/usr/bin/env python3
"""Score IMU-origin TUM trajectories against the SubT-MRS Hawkins reference."""
import argparse
import csv
import io
from pathlib import Path
import zipfile

import numpy as np
from evo.core import metrics, sync, trajectory


def load_reference(path):
    if path.suffix.lower() == ".zip":
        with zipfile.ZipFile(path) as z:
            files = [p for p in z.namelist() if p.split("/")[-1] == "ground_truth_path.csv"]
            if len(files) != 1 or z.getinfo(files[0]).file_size > 10_000_000:
                raise ValueError("Expected one ground_truth_path.csv in the GT archive")
            data = np.loadtxt(io.BytesIO(z.read(files[0])), delimiter=",", skiprows=1)
    elif path.suffix.lower() == ".csv":
        data = np.loadtxt(path, delimiter=",", skiprows=1)
    else:
        return np.loadtxt(path)
    data[:, 0] /= 1e9
    return data


def as_trajectory(data):
    if (data.ndim != 2 or data.shape[1] != 8 or len(data) < 3 or
            not np.isfinite(data).all() or (np.diff(data[:, 0]) <= 0).any()):
        raise ValueError("Expected at least three finite, ordered TUM poses")
    if np.max(np.abs(np.linalg.norm(data[:, 4:], axis=1) - 1)) > 1e-3:
        raise ValueError("Non-unit quaternion")
    return trajectory.PoseTrajectory3D(positions_xyz=data[:, 1:4].copy(),
                                       orientations_quat_wxyz=data[:, [7, 4, 5, 6]].copy(),
                                       timestamps=data[:, 0].copy())


def align(ref, est, max_diff=.01):
    """Use SE(3) alignment without correcting scale. Cross-check with Kabsch."""
    gt, odom = sync.associate_trajectories(as_trajectory(ref), as_trajectory(est),
                                           max_diff=max_diff, offset_2=0.)
    if len(gt.timestamps) < 3:
        raise ValueError(f"Fewer than three timestamp matches within {max_diff} s")
    if min(np.diff(gt.timestamps)) <= 0 or min(np.diff(odom.timestamps)) <= 0:
        raise ValueError("Repeated timestamp association")
    x = odom.positions_xyz - odom.positions_xyz.mean(axis=0)
    y = gt.positions_xyz - gt.positions_xyz.mean(axis=0)
    u, _, v = np.linalg.svd(x.T @ y)
    rot = u @ np.diag([1., 1., np.linalg.det(u @ v)]) @ v
    independent = np.linalg.norm(x @ rot - y, axis=1)
    odom.align(gt, correct_scale=False)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((gt, odom))
    np.testing.assert_allclose(ape.error, independent, rtol=1e-7, atol=1e-7)
    return gt, odom, ape.error


def diagnostics(path, poses):
    with path.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    states = [r for r in rows if r["stage"] in ("updated", "seed", "imu_only")]
    if len(states) != len(poses):
        raise ValueError(f"Trajectory/diagnostic length mismatch: {path}")
    np.testing.assert_allclose([float(r["time"]) for r in states], poses[:, 0], rtol=0, atol=1e-6)
    updated = [r for r in states if r["stage"] == "updated"]
    fixed = [r for r in updated if int(r["fixed_used"]) > 0]
    return dict(frames=len(rows), poses=len(poses), updates=len(updated),
                imu_only=sum(r["stage"] == "imu_only" for r in states),
                fixed_frames=len(fixed), fixed_points=sum(int(r["fixed_used"]) for r in fixed),
                fixed_chi_below_1_5=sum(float(r["chi_pruned"]) >= 1.5 > float(r["chi_final"])
                                        for r in fixed))


def score(ref, files, external=()):
    """External TUM tracks lack the in-process diagnostics of this implementation."""
    files = [*files, *external]
    estimates = {p.stem: np.loadtxt(p) for p in files}
    if not estimates or len(estimates) != len(files):
        raise ValueError("Use distinct run names")
    aligned = {name: align(ref, x) for name, x in estimates.items()}
    common = set.intersection(*(set(t[0].timestamps) for t in aligned.values()))
    if len(common) < 3:
        raise ValueError("Insufficient common timestamps")
    results = []
    for path in files:
        name = path.stem
        poses = estimates[name]
        gt, odom, err = aligned[name]
        # Re-fit each rigid transform on exactly the same GT times for all runs.
        subset = ref[np.isin(ref[:, 0], list(common))]
        _, _, shared = align(subset, poses)
        if len(shared) != len(common):
            raise ValueError("Inconsistent common matches")
        _, _, wider = align(ref, poses, max_diff=.05)
        stats = (dict(poses=len(poses)) if path in external
                 else diagnostics(path.with_suffix(".csv"), poses))
        results.append(dict(
            run=name, **stats,
            reference=len(ref), matched=len(err),
            max_dt_ms=1000*np.max(np.abs(gt.timestamps-odom.timestamps)),
            first_match_s=gt.timestamps[0]-ref[0, 0], last_match_s=gt.timestamps[-1]-ref[0, 0],
            path_m=np.linalg.norm(np.diff(poses[:, 1:4], axis=0), axis=1).sum(),
            rmse_m=np.sqrt(np.mean(err**2)), mean_m=err.mean(), median_m=np.median(err),
            p95_m=np.percentile(err, 95), max_m=err.max(), last_m=err[-1],
            common_matched=len(common), common_rmse_m=np.sqrt(np.mean(shared**2)),
            matched_50ms=len(wider), rmse_50ms_m=np.sqrt(np.mean(wider**2))))
    return results, aligned


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("ground_truth", type=Path, help="official ZIP/CSV or TUM text")
    p.add_argument("trajectories", type=Path, nargs="+", help="TUM files, each with a sibling CSV")
    p.add_argument("--external", type=Path, action="append", default=[],
                   help="additional external TUM track without internal CSV, repeat per file")
    p.add_argument("--out", type=Path, required=True, help="new output CSV")
    p.add_argument("--plot", type=Path, help="optional comparison image for baseline and lodestar")
    args = p.parse_args()
    if args.out.exists() or (args.plot and args.plot.exists()):
        p.error("Choose unused output paths")
    ref = load_reference(args.ground_truth)
    results, aligned = score(ref, args.trajectories, args.external)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys(), lineterminator="\n")
        writer.writeheader()
        for row in results:
            writer.writerow({k: round(v, 9) if isinstance(v, (float, np.floating)) else v
                             for k, v in row.items()})
            print("{run:22} {matched:4}/{reference} matches   APE RMSE {rmse_m:.6f} m   "
                  "common {common_rmse_m:.6f} m".format(**row))
    if args.plot:
        from plot_hawkins import plot
        plot(ref, aligned, args.plot)


if __name__ == "__main__":
    main()
