#!/usr/bin/env python3
import argparse
import math
import os
from dataclasses import dataclass
from typing import List, Optional

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


@dataclass
class AggregateStats:
    total_runs: int
    runs_with_collision: int
    total_collision_events: int
    avg_collision_events: float
    avg_duration_s: float
    min_duration_s: float
    max_duration_s: float
    avg_min_distance_m: float
    min_of_min_distance_m: float
    avg_collision_time_s: float


def _to_float(value: Optional[str]) -> float:
    if value is None:
        return float("nan")
    try:
        return float(value)
    except Exception:
        return float("nan")


def _to_int(value: Optional[str]) -> int:
    if value is None:
        return 0
    try:
        return int(float(value))
    except Exception:
        return 0


def _parse_aggregate_summary(path: str) -> AggregateStats:
    kv = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            if ":" not in line:
                continue
            key, value = line.split(":", 1)
            kv[key.strip()] = value.strip()

    return AggregateStats(
        total_runs=_to_int(kv.get("Total runs")),
        runs_with_collision=_to_int(kv.get("Runs with collision")),
        total_collision_events=_to_int(kv.get("Total collision events")),
        avg_collision_events=_to_float(kv.get("Avg collision events per run")),
        avg_duration_s=_to_float(kv.get("Avg duration [s]")),
        min_duration_s=_to_float(kv.get("Min duration [s]")),
        max_duration_s=_to_float(kv.get("Max duration [s]")),
        avg_min_distance_m=_to_float(kv.get("Avg min distance [m]")),
        min_of_min_distance_m=_to_float(kv.get("Min of min distance [m]")),
        avg_collision_time_s=_to_float(kv.get("Avg collision time [s]")),
    )


def _combine_stats(stats_list: List[AggregateStats]) -> AggregateStats:
    total_runs = sum(s.total_runs for s in stats_list)
    runs_with_collision = sum(s.runs_with_collision for s in stats_list)
    total_collision_events = sum(s.total_collision_events for s in stats_list)

    def weighted_avg(values: List[float]) -> float:
        if total_runs == 0:
            return float("nan")
        acc = 0.0
        for s in stats_list:
            v = values.pop(0)
            if math.isfinite(v):
                acc += v * s.total_runs
        return acc / total_runs

    avg_collision_events = weighted_avg([s.avg_collision_events for s in stats_list])
    avg_duration_s = weighted_avg([s.avg_duration_s for s in stats_list])
    avg_min_distance_m = weighted_avg([s.avg_min_distance_m for s in stats_list])
    avg_collision_time_s = weighted_avg([s.avg_collision_time_s for s in stats_list])

    min_duration_s = min((s.min_duration_s for s in stats_list if math.isfinite(s.min_duration_s)), default=float("nan"))
    max_duration_s = max((s.max_duration_s for s in stats_list if math.isfinite(s.max_duration_s)), default=float("nan"))
    min_of_min_distance_m = min(
        (s.min_of_min_distance_m for s in stats_list if math.isfinite(s.min_of_min_distance_m)),
        default=float("nan"),
    )

    return AggregateStats(
        total_runs=total_runs,
        runs_with_collision=runs_with_collision,
        total_collision_events=total_collision_events,
        avg_collision_events=avg_collision_events,
        avg_duration_s=avg_duration_s,
        min_duration_s=min_duration_s,
        max_duration_s=max_duration_s,
        avg_min_distance_m=avg_min_distance_m,
        min_of_min_distance_m=min_of_min_distance_m,
        avg_collision_time_s=avg_collision_time_s,
    )


def _plot_compare(out_path: str, base: AggregateStats, improved: AggregateStats, base_label: str, improved_label: str) -> None:
    metrics = [
        ("Collision rate", base.runs_with_collision / base.total_runs if base.total_runs else float("nan"),
         improved.runs_with_collision / improved.total_runs if improved.total_runs else float("nan")),
        ("Avg coll/run", base.avg_collision_events, improved.avg_collision_events),
        ("Avg coll time", base.avg_collision_time_s, improved.avg_collision_time_s),
        ("Avg duration", base.avg_duration_s, improved.avg_duration_s),
        ("Avg min dist", base.avg_min_distance_m, improved.avg_min_distance_m),
    ]

    labels = [m[0] for m in metrics]
    base_vals = [m[1] for m in metrics]
    imp_vals = [m[2] for m in metrics]

    x = range(len(labels))
    width = 0.36

    fig, ax = plt.subplots(figsize=(10, 6))
    ax.bar([i - width / 2 for i in x], base_vals, width=width, label=base_label, color="#1f77b4")
    ax.bar([i + width / 2 for i in x], imp_vals, width=width, label=improved_label, color="#2ca02c")

    ax.set_xticks(list(x))
    ax.set_xticklabels(labels, rotation=20, ha="right")
    ax.set_ylabel("Value")
    ax.set_title("Algorithm comparison")
    ax.grid(axis="y", linestyle=":", alpha=0.6)
    ax.legend(loc="best")

    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare aggregate summaries and plot a bar chart")
    parser.add_argument("--baseline", nargs="+", required=True, help="Aggregate summary txt files for baseline")
    parser.add_argument("--improved", nargs="+", required=True, help="Aggregate summary txt files for improved")
    parser.add_argument("--baseline-label", default="Baseline", help="Label for baseline")
    parser.add_argument("--improved-label", default="Improved", help="Label for improved")
    parser.add_argument("--out", default="compare_aggregate.png", help="Output image path")
    args = parser.parse_args()

    base_stats = _combine_stats([_parse_aggregate_summary(p) for p in args.baseline])
    imp_stats = _combine_stats([_parse_aggregate_summary(p) for p in args.improved])

    out_path = os.path.abspath(args.out)
    _plot_compare(out_path, base_stats, imp_stats, args.baseline_label, args.improved_label)
    print("Wrote:", out_path)


if __name__ == "__main__":
    main()
