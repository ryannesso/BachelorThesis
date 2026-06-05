#!/usr/bin/env python3
import argparse
import csv
import math
import os
from collections import Counter
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
import rosbag


@dataclass
class RunMetrics:
    algorithm: str
    bag: str
    duration_s: float
    goal_success: bool
    min_goal_distance_m: float
    final_goal_distance_m: float
    collision: bool
    collision_events: int
    collision_time_s: float
    collision_pct: float
    unsafe_time_s: float
    unsafe_pct: float
    min_center_distance_m: float
    min_clearance_m: float
    avg_linear_v: float
    max_linear_v: float
    avg_abs_angular_w: float


def quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def invert_transform(tx: float, ty: float, yaw: float) -> Tuple[float, float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return -c * tx - s * ty, s * tx - c * ty, -yaw


def apply_transform(x: float, y: float, tx: float, ty: float, yaw: float) -> Tuple[float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return tx + c * x - s * y, ty + s * x + c * y


def finite_nanmin(values: np.ndarray) -> float:
    return float(np.nanmin(values)) if np.isfinite(values).any() else float("nan")


def finite_nanmean(values: np.ndarray) -> float:
    return float(np.nanmean(values)) if np.isfinite(values).any() else float("nan")


def get_latest_tf(tf_odom_map: List[Tuple[float, float, float, float]], ts: float) -> Tuple[float, float, float, float]:
    times = np.array([item[0] for item in tf_odom_map], dtype=float)
    idx = int(np.searchsorted(times, ts, side="right") - 1)
    if idx < 0:
        idx = 0
    return tf_odom_map[idx]


def goal_to_world(
    goal_xy: Optional[Tuple[float, float]],
    goal_frame: Optional[str],
    tf_odom_map: List[Tuple[float, float, float, float]],
    first_robot_time: float,
    init_x: float,
    init_y: float,
    init_yaw: float,
) -> Optional[Tuple[float, float]]:
    if goal_xy is None:
        return None

    if goal_frame in (None, "", "world"):
        return goal_xy

    goal_x_odom, goal_y_odom = goal_xy
    if goal_frame == "map":
        if not tf_odom_map:
            return None
        _, tx, ty, yaw = get_latest_tf(tf_odom_map, first_robot_time)
        inv_tx, inv_ty, inv_yaw = invert_transform(tx, ty, yaw)
        goal_x_odom, goal_y_odom = apply_transform(goal_xy[0], goal_xy[1], inv_tx, inv_ty, inv_yaw)
    elif goal_frame != "odom":
        return None

    c = math.cos(init_yaw)
    s = math.sin(init_yaw)
    return (
        init_x + goal_x_odom * c - goal_y_odom * s,
        init_y + goal_x_odom * s + goal_y_odom * c,
    )


def read_goal_from_bag(bag_path: str) -> Optional[Tuple[Tuple[float, float], Optional[str]]]:
    with rosbag.Bag(bag_path) as bag:
        for topic, msg, _ in bag.read_messages(topics=["/move_base/current_goal", "/move_base/goal"]):
            if topic == "/move_base/current_goal":
                frame = msg.header.frame_id.strip("/") or None
                return (msg.pose.position.x, msg.pose.position.y), frame
            if topic == "/move_base/goal":
                frame = msg.goal.target_pose.header.frame_id.strip("/") or None
                return (
                    msg.goal.target_pose.pose.position.x,
                    msg.goal.target_pose.pose.position.y,
                ), frame
    return None


def infer_common_goal(jobs: List[Tuple[str, str]]) -> Optional[Tuple[Tuple[float, float], Optional[str], str]]:
    for _, bag_path in jobs:
        goal = read_goal_from_bag(bag_path)
        if goal is not None:
            goal_xy, goal_frame = goal
            return goal_xy, goal_frame, bag_path
    return None


def read_bag_metrics(
    bag_path: str,
    algorithm: str,
    robot_radius: float,
    sphere_radius: float,
    safety_margin: float,
    goal_tolerance: float,
    init_x: float,
    init_y: float,
    init_yaw: float,
    goal_override: Optional[Tuple[float, float]],
    goal_frame_override: Optional[str],
) -> RunMetrics:
    robot = {"t": [], "x": [], "y": [], "v": [], "w": [], "x_odom": [], "y_odom": []}
    spheres = {i: {"t": [], "x": [], "y": []} for i in range(1, 10)}
    tf_odom_map: List[Tuple[float, float, float, float]] = []
    goal_xy = goal_override
    goal_frame = goal_frame_override

    with rosbag.Bag(bag_path) as bag:
        for topic, msg, t in bag.read_messages():
            ts = t.to_sec()
            if topic == "/odometry/filtered":
                ox = msg.pose.pose.position.x
                oy = msg.pose.pose.position.y
                c = math.cos(init_yaw)
                s = math.sin(init_yaw)
                robot["t"].append(ts)
                robot["x_odom"].append(ox)
                robot["y_odom"].append(oy)
                robot["x"].append(init_x + ox * c - oy * s)
                robot["y"].append(init_y + ox * s + oy * c)
                robot["v"].append(math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y))
                robot["w"].append(msg.twist.twist.angular.z)
            elif topic.startswith("/moving_sphere_") and topic.endswith("/odom"):
                try:
                    sid = int(topic.split("/")[1].split("_")[2])
                except Exception:
                    continue
                if sid in spheres:
                    spheres[sid]["t"].append(ts)
                    spheres[sid]["x"].append(msg.pose.pose.position.x)
                    spheres[sid]["y"].append(msg.pose.pose.position.y)
            elif topic in ("/tf", "/tf_static"):
                for tr in msg.transforms:
                    parent = tr.header.frame_id.strip("/")
                    child = tr.child_frame_id.strip("/")
                    if (parent == "odom" and child == "map") or (parent == "map" and child == "odom"):
                        tx = tr.transform.translation.x
                        ty = tr.transform.translation.y
                        yaw = quat_to_yaw(tr.transform.rotation)
                        if parent == "map" and child == "odom":
                            tx, ty, yaw = invert_transform(tx, ty, yaw)
                        stamp = tr.header.stamp.to_sec() or ts
                        tf_odom_map.append((stamp, tx, ty, yaw))
            elif topic == "/move_base/current_goal" and goal_override is None:
                goal_xy = (msg.pose.position.x, msg.pose.position.y)
                goal_frame = msg.header.frame_id.strip("/") or None
            elif topic == "/move_base/goal" and goal_override is None:
                goal_xy = (
                    msg.goal.target_pose.pose.position.x,
                    msg.goal.target_pose.pose.position.y,
                )
                goal_frame = msg.goal.target_pose.header.frame_id.strip("/") or None

    if not robot["t"]:
        raise ValueError(f"No /odometry/filtered messages in {bag_path}")

    tf_odom_map.sort(key=lambda item: item[0])
    r_t = np.array(robot["t"], dtype=float)
    r_t_norm = r_t - r_t[0]
    r_x = np.array(robot["x"], dtype=float)
    r_y = np.array(robot["y"], dtype=float)
    r_v = np.array(robot["v"], dtype=float)
    r_w = np.array(robot["w"], dtype=float)

    center_distances = []
    for i, ts in enumerate(r_t):
        dists = []
        for sid in range(1, 10):
            if not spheres[sid]["t"]:
                continue
            sx = np.interp(ts, spheres[sid]["t"], spheres[sid]["x"])
            sy = np.interp(ts, spheres[sid]["t"], spheres[sid]["y"])
            dists.append(math.hypot(r_x[i] - sx, r_y[i] - sy))
        center_distances.append(min(dists) if dists else float("nan"))

    center_distances_np = np.array(center_distances, dtype=float)
    collision_threshold = robot_radius + sphere_radius
    safe_distance = collision_threshold + safety_margin
    clearance_np = center_distances_np - collision_threshold

    coll_mask = np.isfinite(center_distances_np) & (center_distances_np < collision_threshold)
    unsafe_mask = np.isfinite(center_distances_np) & (center_distances_np < safe_distance)

    duration = float(r_t_norm[-1]) if len(r_t_norm) else 0.0
    if len(r_t_norm) >= 2:
        dt = np.diff(r_t_norm)
        collision_time = float(np.sum(dt[coll_mask[:-1]]))
        unsafe_time = float(np.sum(dt[unsafe_mask[:-1]]))
    else:
        collision_time = 0.0
        unsafe_time = 0.0

    collision_events = int(np.sum(coll_mask[1:] & ~coll_mask[:-1]))
    if coll_mask.size and coll_mask[0]:
        collision_events += 1

    goal_world = goal_to_world(
        goal_xy,
        goal_frame,
        tf_odom_map,
        r_t[0],
        init_x,
        init_y,
        init_yaw,
    )
    if goal_world is None:
        min_goal_distance = float("nan")
        final_goal_distance = float("nan")
        goal_success = False
    else:
        goal_dist = np.hypot(r_x - goal_world[0], r_y - goal_world[1])
        min_goal_distance = finite_nanmin(goal_dist)
        final_goal_distance = float(goal_dist[-1])
        goal_success = bool(np.isfinite(goal_dist).any() and np.nanmin(goal_dist) <= goal_tolerance)

    return RunMetrics(
        algorithm=algorithm,
        bag=os.path.basename(bag_path),
        duration_s=duration,
        goal_success=goal_success,
        min_goal_distance_m=min_goal_distance,
        final_goal_distance_m=final_goal_distance,
        collision=bool(np.any(coll_mask)),
        collision_events=collision_events,
        collision_time_s=collision_time,
        collision_pct=(collision_time / duration * 100.0) if duration > 0 else 0.0,
        unsafe_time_s=unsafe_time,
        unsafe_pct=(unsafe_time / duration * 100.0) if duration > 0 else 0.0,
        min_center_distance_m=finite_nanmin(center_distances_np),
        min_clearance_m=finite_nanmin(clearance_np),
        avg_linear_v=finite_nanmean(r_v),
        max_linear_v=float(np.nanmax(r_v)) if len(r_v) else float("nan"),
        avg_abs_angular_w=finite_nanmean(np.abs(r_w)),
    )


def find_bags(path: str) -> List[str]:
    if not path:
        return []
    if os.path.isfile(path) and path.endswith(".bag"):
        return [path]
    bags = []
    for root, _, files in os.walk(path):
        for name in files:
            if name.endswith(".bag"):
                bags.append(os.path.join(root, name))
    return sorted(bags)


def find_bags_many(paths: List[str]) -> List[str]:
    bags = []
    for path in paths:
        bags.extend(find_bags(path))
    return sorted(dict.fromkeys(bags))


def fmt_float(value: float, digits: int = 3) -> str:
    return "" if not np.isfinite(value) else f"{value:.{digits}f}"


def write_runs_csv(metrics: List[RunMetrics], path: str) -> None:
    fields = [
        "algorithm",
        "bag",
        "duration_s",
        "goal_success",
        "min_goal_distance_m",
        "final_goal_distance_m",
        "collision",
        "collision_events",
        "collision_time_s",
        "collision_pct",
        "unsafe_time_s",
        "unsafe_pct",
        "min_center_distance_m",
        "min_clearance_m",
        "avg_linear_v",
        "max_linear_v",
        "avg_abs_angular_w",
    ]
    with open(path, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for m in metrics:
            writer.writerow({
                "algorithm": m.algorithm,
                "bag": m.bag,
                "duration_s": fmt_float(m.duration_s, 2),
                "goal_success": int(m.goal_success),
                "min_goal_distance_m": fmt_float(m.min_goal_distance_m, 3),
                "final_goal_distance_m": fmt_float(m.final_goal_distance_m, 3),
                "collision": int(m.collision),
                "collision_events": m.collision_events,
                "collision_time_s": fmt_float(m.collision_time_s, 2),
                "collision_pct": fmt_float(m.collision_pct, 2),
                "unsafe_time_s": fmt_float(m.unsafe_time_s, 2),
                "unsafe_pct": fmt_float(m.unsafe_pct, 2),
                "min_center_distance_m": fmt_float(m.min_center_distance_m, 3),
                "min_clearance_m": fmt_float(m.min_clearance_m, 3),
                "avg_linear_v": fmt_float(m.avg_linear_v, 3),
                "max_linear_v": fmt_float(m.max_linear_v, 3),
                "avg_abs_angular_w": fmt_float(m.avg_abs_angular_w, 3),
            })


def summarize(group: List[RunMetrics]) -> Dict[str, float]:
    n = len(group)
    if n == 0:
        return {}
    return {
        "runs": n,
        "goal_success": sum(m.goal_success for m in group),
        "goal_success_rate": sum(m.goal_success for m in group) / n,
        "failed_to_goal": n - sum(m.goal_success for m in group),
        "collision_runs": sum(m.collision for m in group),
        "collision_rate": sum(m.collision for m in group) / n,
        "collision_events": sum(m.collision_events for m in group),
        "avg_collision_events": sum(m.collision_events for m in group) / n,
        "avg_duration_s": float(np.nanmean([m.duration_s for m in group])),
        "avg_min_center_distance_m": float(np.nanmean([m.min_center_distance_m for m in group])),
        "avg_min_clearance_m": float(np.nanmean([m.min_clearance_m for m in group])),
        "avg_collision_time_s": float(np.nanmean([m.collision_time_s for m in group])),
    }


def rank_values(values: List[float]) -> List[float]:
    indexed = sorted(enumerate(values), key=lambda item: item[1])
    ranks = [0.0] * len(values)
    i = 0
    while i < len(indexed):
        j = i
        while j + 1 < len(indexed) and indexed[j + 1][1] == indexed[i][1]:
            j += 1
        avg_rank = (i + 1 + j + 1) / 2.0
        for k in range(i, j + 1):
            ranks[indexed[k][0]] = avg_rank
        i = j + 1
    return ranks


def mann_whitney_asymptotic(a: List[float], b: List[float]) -> Tuple[float, float, float, float]:
    a_clean = [float(x) for x in a if np.isfinite(x)]
    b_clean = [float(x) for x in b if np.isfinite(x)]
    n1 = len(a_clean)
    n2 = len(b_clean)
    if n1 < 2 or n2 < 2:
        return float("nan"), float("nan"), float("nan"), float("nan")

    values = a_clean + b_clean
    ranks = rank_values(values)
    rank_sum_a = sum(ranks[:n1])
    u_a = rank_sum_a - n1 * (n1 + 1) / 2.0
    u_b = n1 * n2 - u_a

    n = n1 + n2
    tie_sum = sum(count ** 3 - count for count in Counter(values).values())
    variance = n1 * n2 / 12.0 * ((n + 1) - tie_sum / (n * (n - 1)))
    if variance <= 0:
        return u_a, u_b, float("nan"), float("nan")

    u = min(u_a, u_b)
    mean = n1 * n2 / 2.0
    z = (abs(u - mean) - 0.5) / math.sqrt(variance)
    p_value = math.erfc(abs(z) / math.sqrt(2.0))
    return u_a, u_b, z, p_value


def fisher_exact_2x2(a: int, b: int, c: int, d: int) -> Tuple[float, float]:
    row_1 = a + b
    row_2 = c + d
    col_1 = a + c
    total = row_1 + row_2

    def hypergeom(x: int) -> float:
        return (
            math.comb(col_1, x)
            * math.comb(total - col_1, row_1 - x)
            / math.comb(total, row_1)
        )

    low = max(0, row_1 - (total - col_1))
    high = min(row_1, col_1)
    observed = hypergeom(a)
    p_value = sum(
        hypergeom(x)
        for x in range(low, high + 1)
        if hypergeom(x) <= observed + 1e-12
    )
    odds_ratio = (a * d) / (b * c) if b * c else float("inf")
    return odds_ratio, p_value


def chi_square_2x2(a: int, b: int, c: int, d: int) -> Tuple[float, float]:
    total = a + b + c + d
    denominator = (a + b) * (c + d) * (a + c) * (b + d)
    if denominator == 0:
        return float("nan"), float("nan")
    statistic = total * (a * d - b * c) ** 2 / denominator
    p_value = math.erfc(math.sqrt(statistic / 2.0))
    return statistic, p_value


def try_stats_tests(base: List[RunMetrics], improved: List[RunMetrics]) -> List[str]:
    try:
        from scipy import stats
    except Exception:
        stats = None

    lines = []
    numeric = [
        ("collision_events", [m.collision_events for m in base], [m.collision_events for m in improved]),
        ("duration_s", [m.duration_s for m in base], [m.duration_s for m in improved]),
        ("min_clearance_m", [m.min_clearance_m for m in base], [m.min_clearance_m for m in improved]),
        ("collision_time_s", [m.collision_time_s for m in base], [m.collision_time_s for m in improved]),
    ]
    for name, a, b in numeric:
        a_np = np.array(a, dtype=float)
        b_np = np.array(b, dtype=float)
        a_np = a_np[np.isfinite(a_np)]
        b_np = b_np[np.isfinite(b_np)]
        if len(a_np) < 2 or len(b_np) < 2:
            continue
        if stats is not None:
            mw = stats.mannwhitneyu(a_np, b_np, alternative="two-sided")
            tt = stats.ttest_ind(a_np, b_np, equal_var=False, nan_policy="omit")
            lines.append(f"{name}: Mann-Whitney p={mw.pvalue:.4g}; Welch t-test p={tt.pvalue:.4g}")
        else:
            _, _, _, p_value = mann_whitney_asymptotic(list(a_np), list(b_np))
            lines.append(f"{name}: Mann-Whitney asymptotic p={p_value:.4g}")

    base_success = sum(m.goal_success for m in base)
    imp_success = sum(m.goal_success for m in improved)
    base_fail = len(base) - base_success
    imp_fail = len(improved) - imp_success
    if stats is not None:
        fisher_success = stats.fisher_exact([[base_success, base_fail], [imp_success, imp_fail]])
        success_p = fisher_success.pvalue
    else:
        _, success_p = fisher_exact_2x2(base_success, base_fail, imp_success, imp_fail)
    chi_success, chi_success_p = chi_square_2x2(base_success, base_fail, imp_success, imp_fail)
    lines.append(f"goal_success_rate: Fisher exact p={success_p:.4g}; chi-square p={chi_success_p:.4g}")

    base_coll = sum(m.collision for m in base)
    imp_coll = sum(m.collision for m in improved)
    if stats is not None:
        fisher_collision = stats.fisher_exact(
            [[base_coll, len(base) - base_coll], [imp_coll, len(improved) - imp_coll]]
        )
        collision_p = fisher_collision.pvalue
    else:
        _, collision_p = fisher_exact_2x2(
            base_coll,
            len(base) - base_coll,
            imp_coll,
            len(improved) - imp_coll,
        )
    chi_collision, chi_collision_p = chi_square_2x2(
        base_coll,
        len(base) - base_coll,
        imp_coll,
        len(improved) - imp_coll,
    )
    lines.append(f"collision_rate: Fisher exact p={collision_p:.4g}; chi-square p={chi_collision_p:.4g}")
    return lines


def write_report(metrics: List[RunMetrics], report_path: str) -> None:
    algorithms = sorted(set(m.algorithm for m in metrics))
    groups = {alg: [m for m in metrics if m.algorithm == alg] for alg in algorithms}
    summaries = {alg: summarize(group) for alg, group in groups.items()}

    with open(report_path, "w", encoding="utf-8") as f:
        f.write("# DWA metrics report\n\n")
        f.write("| Metric | " + " | ".join(algorithms) + " |\n")
        f.write("|---|" + "|".join("---:" for _ in algorithms) + "|\n")
        rows = [
            ("Runs", "runs", 0),
            ("Goal success", "goal_success", 0),
            ("Goal success rate", "goal_success_rate", 3),
            ("Failed to goal", "failed_to_goal", 0),
            ("Collision runs", "collision_runs", 0),
            ("Collision rate", "collision_rate", 3),
            ("Collision events", "collision_events", 0),
            ("Avg collision events", "avg_collision_events", 2),
            ("Avg duration [s]", "avg_duration_s", 2),
            ("Avg min center distance [m]", "avg_min_center_distance_m", 3),
            ("Avg min clearance [m]", "avg_min_clearance_m", 3),
            ("Avg collision time [s]", "avg_collision_time_s", 2),
        ]
        for label, key, digits in rows:
            values = []
            for alg in algorithms:
                value = summaries[alg].get(key, float("nan"))
                if isinstance(value, int) or digits == 0:
                    values.append(str(int(value)))
                else:
                    values.append(f"{value:.{digits}f}")
            f.write(f"| {label} | " + " | ".join(values) + " |\n")

        if "DWA" in groups and "improved_DWA" in groups:
            f.write("\n## Statistical tests\n\n")
            for line in try_stats_tests(groups["DWA"], groups["improved_DWA"]):
                f.write(f"- {line}\n")


def main() -> None:
    parser = argparse.ArgumentParser(description="Extract DWA metrics from ROS bag files.")
    parser.add_argument(
        "--dwa-dir",
        required=True,
        nargs="+",
        help="One or more directories or .bag files for baseline DWA.",
    )
    parser.add_argument(
        "--improved-dir",
        required=True,
        nargs="+",
        help="One or more directories or .bag files for improved DWA.",
    )
    parser.add_argument("--output-csv", default="dwa_run_metrics.csv")
    parser.add_argument("--report-md", default="dwa_metrics_report.md")
    parser.add_argument("--robot-radius", type=float, default=0.3)
    parser.add_argument("--sphere-radius", type=float, default=0.25)
    parser.add_argument("--safety-margin", type=float, default=0.1)
    parser.add_argument("--goal-tolerance", type=float, default=1.0)
    parser.add_argument("--goal-x", type=float, default=None)
    parser.add_argument("--goal-y", type=float, default=None)
    parser.add_argument("--goal-frame", choices=["map", "odom", "world"], default=None)
    parser.add_argument(
        "--infer-common-goal",
        action="store_true",
        help="Find the first goal recorded in any bag and use it as the common goal for all bags.",
    )
    parser.add_argument("--init-x", type=float, default=-0.175792)
    parser.add_argument("--init-y", type=float, default=-4.379866)
    parser.add_argument("--init-yaw", type=float, default=1.568965)
    args = parser.parse_args()

    jobs = [("DWA", path) for path in find_bags_many(args.dwa_dir)]
    jobs += [("improved_DWA", path) for path in find_bags_many(args.improved_dir)]
    if not jobs:
        raise SystemExit("No .bag files found.")

    goal_override = None
    goal_frame_override = args.goal_frame
    if args.goal_x is not None and args.goal_y is not None:
        goal_override = (args.goal_x, args.goal_y)
        if goal_frame_override is None:
            raise SystemExit("--goal-frame is required when --goal-x and --goal-y are provided.")
        print(
            "Using manual common goal: "
            f"x={goal_override[0]:.3f}, y={goal_override[1]:.3f}, frame={goal_frame_override}"
        )
    elif args.infer_common_goal:
        inferred_goal = infer_common_goal(jobs)
        if inferred_goal is None:
            raise SystemExit("Could not infer a common goal: no /move_base/current_goal or /move_base/goal found.")
        goal_override, goal_frame_override, source_bag = inferred_goal
        print(
            "Inferred common goal from {}: x={:.3f}, y={:.3f}, frame={}".format(
                source_bag,
                goal_override[0],
                goal_override[1],
                goal_frame_override or "world",
            )
        )

    metrics = []
    for algorithm, bag_path in jobs:
        print(f"Processing {algorithm}: {bag_path}")
        metrics.append(
            read_bag_metrics(
                bag_path=bag_path,
                algorithm=algorithm,
                robot_radius=args.robot_radius,
                sphere_radius=args.sphere_radius,
                safety_margin=args.safety_margin,
                goal_tolerance=args.goal_tolerance,
                init_x=args.init_x,
                init_y=args.init_y,
                init_yaw=args.init_yaw,
                goal_override=goal_override,
                goal_frame_override=goal_frame_override,
            )
        )

    write_runs_csv(metrics, args.output_csv)
    write_report(metrics, args.report_md)
    print(f"Wrote {args.output_csv}")
    print(f"Wrote {args.report_md}")


if __name__ == "__main__":
    main()
