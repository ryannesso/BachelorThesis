#!/usr/bin/env python3
import argparse
import csv
import math
import os
from dataclasses import dataclass
from typing import Dict, List, Optional

import matplotlib.pyplot as plt
import numpy as np


DEFAULT_HARD_COLLISION_THRESHOLD = 0.55


@dataclass
class RunSummary:
    bag: str
    duration_s: float
    min_distance_m: float
    collision: bool
    collision_time_s: float
    collision_pct: float
    unsafe_time_s: float
    unsafe_pct: float
    avg_linear_v: float
    max_linear_v: float
    avg_abs_angular_w: float
    closest_sphere_id: Optional[int]
    closest_sphere_min_m: float
    experiment_success: bool
    source_dir: str


def _to_float(value: str) -> float:
    try:
        return float(value)
    except Exception:
        return float("nan")


def _to_bool(value: str) -> bool:
    return str(value).strip().lower() in ("true", "1", "yes")


def _to_int_or_none(value: str) -> Optional[int]:
    val = str(value).strip()
    if not val:
        return None
    try:
        return int(val)
    except Exception:
        return None


def load_summary_csv(path: str, source_dir: str) -> Optional[RunSummary]:
    try:
        with open(path, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            row = next(reader, None)
            if not row:
                return None
    except Exception:
        return None

    return RunSummary(
        bag=row.get("bag", ""),
        duration_s=_to_float(row.get("duration_s", "nan")),
        min_distance_m=_to_float(row.get("min_distance_m", "nan")),
        collision=_to_bool(row.get("collision", "false")),
        collision_time_s=_to_float(row.get("collision_time_s", "nan")),
        collision_pct=_to_float(row.get("collision_pct", "nan")),
        unsafe_time_s=_to_float(row.get("unsafe_time_s", "nan")),
        unsafe_pct=_to_float(row.get("unsafe_pct", "nan")),
        avg_linear_v=_to_float(row.get("avg_linear_v", "nan")),
        max_linear_v=_to_float(row.get("max_linear_v", "nan")),
        avg_abs_angular_w=_to_float(row.get("avg_abs_angular_w", "nan")),
        closest_sphere_id=_to_int_or_none(row.get("closest_sphere_id", "")),
        closest_sphere_min_m=_to_float(row.get("closest_sphere_min_m", "nan")),
        experiment_success=_to_bool(row.get("experiment_success", "false")),
        source_dir=source_dir,
    )


def load_summary_txt(path: str, source_dir: str) -> Optional[RunSummary]:
    try:
        with open(path, "r", encoding="utf-8") as f:
            lines = f.readlines()
    except Exception:
        return None

    kv: Dict[str, str] = {}
    for line in lines:
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        kv[key.strip()] = value.strip()

    if not kv:
        return None

    return RunSummary(
        bag=kv.get("Bag", ""),
        duration_s=_to_float(kv.get("Duration_s", "nan")),
        min_distance_m=_to_float(kv.get("Min_distance_m", "nan")),
        collision=_to_bool(kv.get("Collision", "false")),
        collision_time_s=_to_float(kv.get("Collision_time_s", "nan")),
        collision_pct=_to_float(kv.get("Collision_pct", "nan")),
        unsafe_time_s=_to_float(kv.get("Unsafe_time_s", "nan")),
        unsafe_pct=_to_float(kv.get("Unsafe_pct", "nan")),
        avg_linear_v=_to_float(kv.get("Avg_linear_v", "nan")),
        max_linear_v=_to_float(kv.get("Max_linear_v", "nan")),
        avg_abs_angular_w=_to_float(kv.get("Avg_abs_angular_w", "nan")),
        closest_sphere_id=_to_int_or_none(kv.get("Closest_sphere_id", "")),
        closest_sphere_min_m=_to_float(kv.get("Closest_sphere_min_m", "nan")),
        experiment_success=_to_bool(kv.get("Experiment_success", "false")),
        source_dir=source_dir,
    )


def load_run_summary(run_dir: str) -> Optional[RunSummary]:
    csv_path = os.path.join(run_dir, "summary.csv")
    if os.path.isfile(csv_path):
        summary = load_summary_csv(csv_path, run_dir)
        if summary:
            return summary

    txt_path = os.path.join(run_dir, "summary.txt")
    if os.path.isfile(txt_path):
        return load_summary_txt(txt_path, run_dir)

    return None


def classify_severity(min_distance_m: float, hard_threshold: float) -> str:
    if not math.isfinite(min_distance_m):
        return "unknown"
    if min_distance_m < hard_threshold:
        return "hard_collision"
    return "no_collision"


def aggregate_runs(root_dir: str) -> List[RunSummary]:
    runs: List[RunSummary] = []
    for name in sorted(os.listdir(root_dir)):
        run_dir = os.path.join(root_dir, name)
        if not os.path.isdir(run_dir):
            continue
        summary = load_run_summary(run_dir)
        if summary:
            runs.append(summary)
    return runs


def write_aggregate_csv(output_path: str, runs: List[RunSummary], severity_by_run: Dict[str, str]) -> None:
    fields = [
        "bag",
        "duration_s",
        "min_distance_m",
        "collision",
        "collision_time_s",
        "collision_pct",
        "unsafe_time_s",
        "unsafe_pct",
        "avg_linear_v",
        "max_linear_v",
        "avg_abs_angular_w",
        "closest_sphere_id",
        "closest_sphere_min_m",
        "experiment_success",
        "severity",
        "hard_collision",
        "source_dir",
    ]

    with open(output_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for run in runs:
            writer.writerow(
                {
                    "bag": run.bag,
                    "duration_s": f"{run.duration_s:.2f}",
                    "min_distance_m": f"{run.min_distance_m:.3f}",
                    "collision": run.collision,
                    "collision_time_s": f"{run.collision_time_s:.2f}",
                    "collision_pct": f"{run.collision_pct:.2f}",
                    "unsafe_time_s": f"{run.unsafe_time_s:.2f}",
                    "unsafe_pct": f"{run.unsafe_pct:.2f}",
                    "avg_linear_v": f"{run.avg_linear_v:.3f}",
                    "max_linear_v": f"{run.max_linear_v:.3f}",
                    "avg_abs_angular_w": f"{run.avg_abs_angular_w:.3f}",
                    "closest_sphere_id": run.closest_sphere_id if run.closest_sphere_id is not None else "",
                    "closest_sphere_min_m": f"{run.closest_sphere_min_m:.3f}",
                    "experiment_success": run.experiment_success,
                    "severity": severity_by_run.get(run.bag, "unknown"),
                    "hard_collision": severity_by_run.get(run.bag, "unknown") == "hard_collision",
                    "source_dir": run.source_dir,
                }
            )


def write_aggregate_txt(
    output_path: str,
    runs: List[RunSummary],
    severity_by_run: Dict[str, str],
    hard_threshold: float,
) -> None:
    min_distances = np.array([r.min_distance_m for r in runs], dtype=float)
    collision_times = np.array([r.collision_time_s for r in runs], dtype=float)
    unsafe_pcts = np.array([r.unsafe_pct for r in runs], dtype=float)
    durations = np.array([r.duration_s for r in runs], dtype=float)

    total = len(runs)
    hard_count = sum(1 for r in runs if severity_by_run.get(r.bag) == "hard_collision")
    ok_count = sum(1 for r in runs if severity_by_run.get(r.bag) == "no_collision")
    unknown_count = total - hard_count - ok_count

    avg_min_dist = float(np.nanmean(min_distances)) if total else float("nan")
    min_min_dist = float(np.nanmin(min_distances)) if total else float("nan")
    avg_collision_time = float(np.nanmean(collision_times)) if total else float("nan")
    avg_unsafe_pct = float(np.nanmean(unsafe_pcts)) if total else float("nan")
    avg_duration = float(np.nanmean(durations)) if total else float("nan")
    min_duration = float(np.nanmin(durations)) if total else float("nan")
    max_duration = float(np.nanmax(durations)) if total else float("nan")

    with open(output_path, "w", encoding="utf-8") as f:
        f.write("Aggregate summary\n")
        f.write("Total runs: {}\n".format(total))
        f.write("Hard collision threshold: {:.3f} m\n".format(hard_threshold))
        f.write("No collision: {}\n".format(ok_count))
        f.write("Hard collision: {}\n".format(hard_count))
        f.write("Unknown: {}\n".format(unknown_count))
        f.write("Avg min distance [m]: {:.3f}\n".format(avg_min_dist))
        f.write("Min of min distance [m]: {:.3f}\n".format(min_min_dist))
        f.write("Avg collision time [s]: {:.2f}\n".format(avg_collision_time))
        f.write("Avg unsafe pct [%]: {:.2f}\n".format(avg_unsafe_pct))
        f.write("Avg duration [s]: {:.2f}\n".format(avg_duration))
        f.write("Min duration [s]: {:.2f}\n".format(min_duration))
        f.write("Max duration [s]: {:.2f}\n".format(max_duration))
        f.write("\nRuns with collision:\n")

        for run in runs:
            sev = severity_by_run.get(run.bag, "unknown")
            if sev == "hard_collision":
                f.write(
                    "- {} | min_dist={:.3f} | collision_time_s={:.2f} | severity={}\n".format(
                        run.bag,
                        run.min_distance_m,
                        run.collision_time_s,
                        sev,
                    )
                )


def plot_aggregate(output_path: str, runs: List[RunSummary], severity_by_run: Dict[str, str], hard_threshold: float) -> None:
    if not runs:
        return

    severity_colors = {
        "no_collision": "#2ca02c",
        "hard_collision": "#d62728",
        "unknown": "#7f7f7f",
    }

    counts = {
        "no_collision": 0,
        "hard_collision": 0,
        "unknown": 0,
    }
    for run in runs:
        counts[severity_by_run.get(run.bag, "unknown")] += 1

    fig, axes = plt.subplots(3, 1, figsize=(11, 12))

    labels = ["no_collision", "hard_collision", "unknown"]
    axes[0].bar(
        labels,
        [counts[l] for l in labels],
        color=[severity_colors[l] for l in labels],
    )
    axes[0].set_title("Collision severity counts")
    axes[0].set_ylabel("Runs")
    axes[0].grid(axis="y", linestyle=":", alpha=0.6)

    xs = np.arange(len(runs))
    ys = np.array([r.min_distance_m for r in runs], dtype=float)
    colors = [severity_colors[severity_by_run.get(r.bag, "unknown")] for r in runs]

    axes[1].scatter(xs, ys, c=colors, s=50, edgecolors="black", linewidths=0.4)
    axes[1].axhline(hard_threshold, color="#8c564b", linestyle=":", linewidth=1.5, label="hard threshold")
    axes[1].set_title("Min distance per run")
    axes[1].set_xlabel("Run index")
    axes[1].set_ylabel("Min distance [m]")
    axes[1].legend(loc="best")
    axes[1].grid(True, linestyle=":", alpha=0.6)

    durations = np.array([r.duration_s for r in runs], dtype=float)
    axes[2].scatter(xs, durations, c=colors, s=50, edgecolors="black", linewidths=0.4)
    axes[2].set_title("Duration per run")
    axes[2].set_xlabel("Run index")
    axes[2].set_ylabel("Duration [s]")
    axes[2].grid(True, linestyle=":", alpha=0.6)

    fig.tight_layout()
    fig.savefig(output_path, dpi=300)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Aggregate summary.csv/summary.txt in bp_ok/9_sph")
    parser.add_argument(
        "--root",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "bp_ok", "9_sph"),
        help="Root directory with run subfolders",
    )
    parser.add_argument(
        "--hard-threshold",
        type=float,
        default=DEFAULT_HARD_COLLISION_THRESHOLD,
        help="Hard collision threshold in meters",
    )
    args = parser.parse_args()

    runs = aggregate_runs(args.root)
    if not runs:
        print("No runs found under: {}".format(args.root))
        return

    severity_by_run = {}
    for run in runs:
        severity_by_run[run.bag] = classify_severity(
            run.min_distance_m,
            args.hard_threshold,
        )

    output_dir = args.root
    os.makedirs(output_dir, exist_ok=True)

    write_aggregate_csv(os.path.join(output_dir, "aggregate_summary.csv"), runs, severity_by_run)
    write_aggregate_txt(
        os.path.join(output_dir, "aggregate_summary.txt"),
        runs,
        severity_by_run,
        args.hard_threshold,
    )
    plot_aggregate(
        os.path.join(output_dir, "aggregate_summary.png"),
        runs,
        severity_by_run,
        args.hard_threshold,
    )

    print("Aggregate summary written to: {}".format(output_dir))


if __name__ == "__main__":
    main()
