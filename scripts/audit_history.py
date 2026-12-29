#!/usr/bin/env python3
"""Hawkins replay matrix and independent scoring of history diagnostics.

All estimators finish before the ground truth is opened. Use --score-only
to check an existing set of trajectories without replaying the bag.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
import yaml

from evaluate_hawkins import load_reference, score

POLICIES = ("repeat", "once", "disjoint", "tempered")
HERE = Path(__file__).resolve().parent


def cases(secondary=False):
    jobs = {"baseline": ["--mode", "baseline"], "da_de": ["--mode", "da_de"]}
    for policy in POLICIES:
        jobs[policy] = ["--history-policy", policy]
    for name in ("baseline", *POLICIES):
        jobs["quiet_"+name] = jobs[name]+["--wait-still"]
    jobs["single_2R"] = jobs["baseline"]
    jobs["prune_2R"] = jobs["da_de"]
    jobs["tempered_active"] = jobs["tempered"]+["--fixed", "0"]
    jobs["tempered_fixed"] = jobs["tempered"]+["--active", "0"]
    if not secondary:
        for k in range(1, 5):
            jobs["disjoint_"+str(k)] = jobs["disjoint"]+["--phase", str(k)]
        jobs["tempered_askf"] = jobs["tempered"]+["--mode", "da_askf"]
        for name in ("prune_2R", "tempered_active", "tempered_fixed"):
            jobs["quiet_"+name] = jobs[name]+["--wait-still"]
    return jobs


def run(exe, folder, bag, jobs, workers):
    folder.mkdir(parents=True, exist_ok=False)
    cfg = HERE.parent/"config/subt_longcorridor.yaml"
    data = yaml.safe_load(cfg.read_text(encoding="utf-8"))
    # Match the first-admission precision of tempered without any window.
    data["lodestar"]["lio"]["laser_point_cov"] *= 2
    control = folder/"twice_variance.yaml"
    control.write_text(yaml.safe_dump(data), encoding="utf-8")
    def replay_one(label):
        config = control if label.endswith("_2R") else cfg
        subprocess.run([sys.executable, "-B", str(HERE/"replay.py"), str(bag),
                        "--exe", str(exe), "--out", str(folder/label), "--audit-history",
                        "--config", str(config), *jobs[label]], check=True)

    with ThreadPoolExecutor(max_workers=workers) as pool:
        list(pool.map(replay_one, jobs))


def write(path, rows):
    with path.open("x", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: format(v, ".12g") if isinstance(v, (float, np.floating)) else v
                             for k, v in row.items()})


def diagnostics(path):
    with path.open(encoding="utf-8", newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["stage"] == "updated"]
    if not rows:
        raise ValueError(f"No updated poses in {path}")
    keys = ("active_used", "fixed_used", "current_used", "active_reused", "fixed_reused",
            "max_uses", "oldest_s", "current_weight", "active_weight", "fixed_weight",
            "position_trace", "active_delta_m", "fixed_delta_m", "fixed_trace_drop",
            "chi_pruned", "chi_final")
    d = {k: np.array([float(r[k]) for r in rows]) for k in keys}
    for k in keys:
        v = d[k]
        if k.startswith("chi_"):
            if np.isnan(v).any():
                raise ValueError(f"Invalid geometry in {path}")
        elif not np.isfinite(v).all() or (k != "fixed_trace_drop" and (v < 0).any()):
            raise ValueError(f"Invalid {k} or missing --audit-history in {path}")
    for role in ("active", "fixed"):
        if np.any(d[role+"_reused"] > d[role+"_used"]):
            raise ValueError(f"Inconsistent reuse counts in {path}")
    return d


def summarize(row, d, flags):
    policy = flags[flags.index("--history-policy")+1] if "--history-policy" in flags else "repeat"
    active = d["active_used"] > 0
    fixed = d["fixed_used"] > 0
    repeated = d["active_reused"] + d["fixed_reused"]
    fresh = d["current_used"]+d["active_used"]+d["fixed_used"]-repeated
    mass = d["current_weight"]+d["active_weight"]+d["fixed_weight"]
    if policy in ("once", "disjoint") and (repeated.any() or d["max_uses"].max() > 1):
        raise ValueError(f"Duplicate observation in {row['run']}")
    if policy == "tempered" and np.any(np.cumsum(mass-fresh) > 1e-5):
        raise ValueError(f"Information budget exceeded in {row['run']}")
    if np.any(d["fixed_trace_drop"] < -1e-9):
        raise ValueError(f"Unexpected trace increase in {row['run']}")

    def quantile(key, mask, q=.5):
        return np.quantile(d[key][mask], q) if mask.any() else ""

    return dict(row, policy=policy, current_points=int(d["current_used"].sum()),
                active_points=int(d["active_used"].sum()),
                active_reused=int(d["active_reused"].sum()), fixed_reused=int(d["fixed_reused"].sum()),
                max_uses=int(d["max_uses"].max()), oldest_s=d["oldest_s"].max(),
                distinct_rows=int(fresh.sum()), total_weight=mass.sum(),
                fixed_weight=d["fixed_weight"].sum(), median_trace_m2=np.median(d["position_trace"]),
                median_chi_before=np.median(d["chi_pruned"]), median_chi_after=np.median(d["chi_final"]),
                active_median_m=quantile("active_delta_m", active),
                active_p95_m=quantile("active_delta_m", active, .95),
                fixed_median_m=quantile("fixed_delta_m", fixed),
                fixed_p95_m=quantile("fixed_delta_m", fixed, .95),
                fixed_max_m=quantile("fixed_delta_m", fixed, 1.))


def age_groups(name, d):
    for lo, hi in ((0, 1), (1, 10), (10, np.inf)):
        m = (d["fixed_used"] > 0) & (d["oldest_s"] >= lo) & (d["oldest_s"] < hi)
        if not m.any():
            continue
        delta = d["fixed_delta_m"][m]
        yield dict(run=name, oldest_from_s=lo, oldest_below_s=hi, updates=int(m.sum()),
                   median_chi_before=np.median(d["chi_pruned"][m]),
                   median_chi_after=np.median(d["chi_final"][m]),
                   median_delta_m=np.median(delta), p95_delta_m=np.quantile(delta, .95),
                   max_delta_m=delta.max())


def evaluate(folder, jobs, reference, output, build):
    files = [folder/(name+".tum") for name in jobs]
    results, aligned = score(reference, files)
    summaries, groups, segments = [], [], []
    for row in results:
        name = row["run"]
        expected = 2753 if name.startswith("quiet_") else 2777
        if (row["frames"], row["poses"], row["updates"]) != (expected, expected-2, expected-3):
            raise ValueError(f"Incomplete Hawkins replay: {name}")
        d = diagnostics(folder/(name+".csv"))
        summaries.append(summarize(row, d, jobs[name]))
        groups.extend(age_groups(name, d))
        gt, _, error = aligned[name]
        elapsed = gt.timestamps-reference[0, 0]
        # Restrict the globally aligned residuals, never refit a segment.
        for start in range(0, 280, 60):
            stop = min(280, start+60)
            err = error[(elapsed >= start) & (elapsed < stop)]
            segments.append(dict(run=name, start_s=start, stop_s=stop, count=len(err),
                                 sum_squared_m2=err@err, rmse_m=np.sqrt(np.mean(err**2))))
        print(build, name, f"{row['rmse_m']:.6f} m", flush=True)
    write(output/("history_"+build+".csv"), summaries)
    if build == "primary":
        write(output/"history_ages.csv", groups)
        write(output/"history_segments.csv", segments)
    return summaries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gt", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True, help="new directory for aggregate CSVs")
    parser.add_argument("--exe", type=Path)
    parser.add_argument("--bag", type=Path)
    parser.add_argument("--exe33", type=Path, help="optional executable built against Eigen 3.3.7")
    parser.add_argument("--jobs", type=int, default=1, help="max concurrent independent estimators")
    parser.add_argument("--score-only", action="store_true")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    if args.out.exists():
        parser.error("choose a new summary directory")
    if not args.score_only:
        if not args.exe or not args.bag:
            parser.error("provide --exe and --bag to replay")
        run(args.exe, args.runs, args.bag, cases(), args.jobs)
        if args.exe33:
            run(args.exe33, args.runs/"eigen33", args.bag, cases(True), args.jobs)
    args.out.mkdir(parents=True)
    ref = load_reference(args.gt)
    evaluate(args.runs, cases(), ref, args.out, "primary")
    if (args.runs/"eigen33").is_dir():
        evaluate(args.runs/"eigen33", cases(True), ref, args.out, "eigen33")


if __name__ == "__main__":
    main()
