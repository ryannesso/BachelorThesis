#!/usr/bin/env python3
import argparse
import csv
import math
import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag
from matplotlib.lines import Line2D


BAG_FILE = "/home/ryannesso/catkin_ws/src/TP_MRVK/docs/bags/bp_ok/9_sph/imp/1_pokus/bags/imp9_7.bag"
ROBOT_RADIUS = 0.3
SPHERE_RADIUS = 0.25
SAFETY_MARGIN = 0.1
COLLISION_THRESHOLD = ROBOT_RADIUS + SPHERE_RADIUS
SAFE_DISTANCE = COLLISION_THRESHOLD + SAFETY_MARGIN
USE_TF_FOR_MAP = True
GOAL_REACHED_RADIUS = 1.0


@dataclass
class EventMarker:
    key: str
    label: str
    time_s: float
    color: str
    linestyle: str = "--"


def quat_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def invert_transform(tx, ty, yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)
    inv_x = -c * tx - s * ty
    inv_y = s * tx - c * ty
    inv_yaw = -yaw
    return inv_x, inv_y, inv_yaw


def apply_transform(x, y, tx, ty, yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)
    out_x = tx + c * x - s * y
    out_y = ty + s * x + c * y
    return out_x, out_y


def first_crossing(values: np.ndarray, threshold: float, direction: str) -> Optional[int]:
    if values.size == 0:
        return None
    finite = np.isfinite(values)
    if not finite.any():
        return None
    for i in range(1, len(values)):
        if not finite[i] or not finite[i - 1]:
            continue
        prev_v = values[i - 1]
        curr_v = values[i]
        if direction == "down" and prev_v >= threshold and curr_v < threshold:
            return i
        if direction == "up" and prev_v < threshold and curr_v >= threshold:
            return i
    if finite[0]:
        if direction == "down" and values[0] < threshold:
            return 0
        if direction == "up" and values[0] >= threshold:
            return 0
    return None


def first_crossing_after(values: np.ndarray, threshold: float, direction: str, start_idx: int) -> Optional[int]:
    if values.size == 0 or start_idx >= len(values):
        return None
    finite = np.isfinite(values)
    for i in range(max(1, start_idx), len(values)):
        if not finite[i] or not finite[i - 1]:
            continue
        prev_v = values[i - 1]
        curr_v = values[i]
        if direction == "down" and prev_v >= threshold and curr_v < threshold:
            return i
        if direction == "up" and prev_v < threshold and curr_v >= threshold:
            return i
    return None


def write_events_summary(output_dir: str, events: List[EventMarker]) -> None:
    txt_path = os.path.join(output_dir, "6_composite_events.txt")
    csv_path = os.path.join(output_dir, "6_composite_events.csv")

    with open(txt_path, "w", encoding="utf-8") as f:
        for event in events:
            f.write(f"{event.key}: {event.label} @ {event.time_s:.3f}s\n")

    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["key", "label", "time_s"])
        for event in events:
            writer.writerow([event.key, event.label, f"{event.time_s:.6f}"])


def add_event_lines(axes: List[plt.Axes], events: List[EventMarker]) -> None:
    legend_seen = set()
    for ax in axes:
        for event in events:
            label = event.label if event.key not in legend_seen else None
            ax.axvline(
                event.time_s,
                color=event.color,
                linestyle=event.linestyle,
                linewidth=1.4,
                alpha=0.9,
                label=label,
            )
            legend_seen.add(event.key)


def main():
    parser = argparse.ArgumentParser(description="Generate composite annotated time-series plots from rosbag")
    parser.add_argument("--bag", default=BAG_FILE, help="Path to bag file")
    parser.add_argument("--output-root", default=None, help="Root output directory for results")
    parser.add_argument("--goal-x", type=float, default=11.821, help="Goal X override")
    parser.add_argument("--goal-y", type=float, default=0.5, help="Goal Y override")
    parser.add_argument(
        "--goal-frame",
        choices=["map", "odom", "world"],
        default="map",
        help="Frame for goal override coordinates",
    )
    parser.add_argument("--init-x", type=float, default=-0.175792, help="Init X for odom->world")
    parser.add_argument("--init-y", type=float, default=-4.379866, help="Init Y for odom->world")
    parser.add_argument("--init-yaw", type=float, default=1.568965, help="Init yaw for odom->world")
    args = parser.parse_args()

    bag_path = args.bag
    output_root = args.output_root or os.path.dirname(os.path.abspath(__file__))
    bag_basename = os.path.splitext(os.path.basename(bag_path))[0]
    output_dir = os.path.join(output_root, bag_basename)
    os.makedirs(output_dir, exist_ok=True)

    print(f"Opening bag: {bag_path}")
    bag = rosbag.Bag(bag_path)

    robot = {"t": [], "x": [], "y": [], "v": [], "w": [], "x_odom": [], "y_odom": []}
    spheres: Dict[int, Dict[str, List[float]]] = {i: {"t": [], "x": [], "y": []} for i in range(1, 10)}
    tf_odom_map: List[Tuple[float, float, float, float]] = []
    goal_xy = None
    goal_frame = None

    for topic, msg, t in bag.read_messages():
        if topic == "/odometry/filtered":
            robot["t"].append(t.to_sec())

            orig_x = msg.pose.pose.position.x
            orig_y = msg.pose.pose.position.y
            robot["x_odom"].append(orig_x)
            robot["y_odom"].append(orig_y)

            world_x = args.init_x + orig_x * np.cos(args.init_yaw) - orig_y * np.sin(args.init_yaw)
            world_y = args.init_y + orig_x * np.sin(args.init_yaw) + orig_y * np.cos(args.init_yaw)

            robot["x"].append(world_x)
            robot["y"].append(world_y)

            vx = msg.twist.twist.linear.x
            vy = msg.twist.twist.linear.y
            robot["v"].append(np.hypot(vx, vy))
            robot["w"].append(msg.twist.twist.angular.z)

        elif topic.startswith("/moving_sphere_"):
            try:
                sphere_id = int(topic.split("/")[1].split("_")[2])
                spheres[sphere_id]["t"].append(t.to_sec())
                spheres[sphere_id]["x"].append(msg.pose.pose.position.x)
                spheres[sphere_id]["y"].append(msg.pose.pose.position.y)
            except Exception:
                pass

        elif topic == "/tf" or topic == "/tf_static":
            for tr in msg.transforms:
                parent = tr.header.frame_id.strip("/")
                child = tr.child_frame_id.strip("/")
                if (parent == "odom" and child == "map") or (parent == "map" and child == "odom"):
                    tx = tr.transform.translation.x
                    ty = tr.transform.translation.y
                    yaw = quat_to_yaw(tr.transform.rotation)
                    if parent == "map" and child == "odom":
                        tx, ty, yaw = invert_transform(tx, ty, yaw)
                    stamp = tr.header.stamp.to_sec() or t.to_sec()
                    tf_odom_map.append((stamp, tx, ty, yaw))

        elif topic == "/move_base/current_goal":
            goal_xy = (msg.pose.position.x, msg.pose.position.y)
            goal_frame = msg.header.frame_id.strip("/") or None
        elif topic == "/move_base/goal":
            goal_xy = (
                msg.goal.target_pose.pose.position.x,
                msg.goal.target_pose.pose.position.y,
            )
            goal_frame = msg.goal.target_pose.header.frame_id.strip("/") or None

    bag.close()

    if not robot["t"]:
        print("No /odometry/filtered messages found. Nothing to plot.")
        return

    r_t = np.array(robot["t"], dtype=float)
    t0 = r_t[0]
    r_t_norm = r_t - t0
    r_x_world = np.array(robot["x"], dtype=float)
    r_y_world = np.array(robot["y"], dtype=float)
    r_x_odom = np.array(robot["x_odom"], dtype=float)
    r_y_odom = np.array(robot["y_odom"], dtype=float)
    r_v = np.array(robot["v"], dtype=float)
    r_w = np.array(robot["w"], dtype=float)

    use_tf_map = USE_TF_FOR_MAP and len(tf_odom_map) > 0
    if use_tf_map:
        tf_odom_map.sort(key=lambda item: item[0])
        tf_times = np.array([item[0] for item in tf_odom_map], dtype=float)

        def get_tf_at(ts):
            idx = int(np.searchsorted(tf_times, ts, side="right") - 1)
            if idx < 0:
                idx = 0
            return tf_odom_map[idx]

    goal_xy_world = None
    goal_source = "bag" if goal_xy is not None else None

    if args.goal_x is not None and args.goal_y is not None:
        goal_xy = (args.goal_x, args.goal_y)
        goal_frame = args.goal_frame
        goal_source = "args"

    if goal_xy is not None and goal_frame is not None:
        if goal_frame == "world":
            goal_xy_world = goal_xy
        else:
            goal_x_odom, goal_y_odom = goal_xy
            if goal_frame == "map":
                if use_tf_map:
                    _, tx, ty, yaw = get_tf_at(r_t[0])
                    inv_tx, inv_ty, inv_yaw = invert_transform(tx, ty, yaw)
                    goal_x_odom, goal_y_odom = apply_transform(goal_x_odom, goal_y_odom, inv_tx, inv_ty, inv_yaw)
                else:
                    print("No map<->odom TF found; cannot transform goal from map.")
                    goal_x_odom = None
            elif goal_frame != "odom":
                print(f"Unsupported goal frame: {goal_frame}. Use --goal-frame map|odom|world.")
                goal_x_odom = None

            if goal_x_odom is not None:
                c = np.cos(args.init_yaw)
                s = np.sin(args.init_yaw)
                goal_x_world = args.init_x + goal_x_odom * c - goal_y_odom * s
                goal_y_world = args.init_y + goal_x_odom * s + goal_y_odom * c
                goal_xy_world = (goal_x_world, goal_y_world)

        if goal_xy_world is not None:
            print(f"Goal (world) [{goal_source}]: {goal_xy_world[0]:.3f}, {goal_xy_world[1]:.3f}")

    distances_to_spheres: Dict[int, List[float]] = {sid: [] for sid in range(1, 10)}
    min_distances = []
    nearest_sphere_ids = []

    for i in range(len(r_t)):
        current_time = r_t[i]
        curr_rx = r_x_world[i]
        curr_ry = r_y_world[i]
        dists = []
        valid_ids = []

        for sid in range(1, 10):
            if len(spheres.get(sid, {}).get("t", [])) == 0:
                distances_to_spheres[sid].append(float("nan"))
                continue

            sx = np.interp(current_time, spheres[sid]["t"], spheres[sid]["x"])
            sy = np.interp(current_time, spheres[sid]["t"], spheres[sid]["y"])
            dist = np.hypot(curr_rx - sx, curr_ry - sy)
            dists.append(dist)
            valid_ids.append(sid)
            distances_to_spheres[sid].append(dist)

        if dists:
            best_idx = int(np.argmin(dists))
            min_distances.append(dists[best_idx])
            nearest_sphere_ids.append(valid_ids[best_idx])
        else:
            min_distances.append(float("nan"))
            nearest_sphere_ids.append(float("nan"))

    min_distances_np = np.array(min_distances, dtype=float)
    nearest_sphere_ids_np = np.array(nearest_sphere_ids, dtype=float)

    goal_distance = None
    if goal_xy_world is not None:
        goal_distance = np.hypot(r_x_world - goal_xy_world[0], r_y_world - goal_xy_world[1])

    events: List[EventMarker] = []
    unsafe_entry_idx = first_crossing(min_distances_np, SAFE_DISTANCE, "down")
    collision_entry_idx = first_crossing(min_distances_np, COLLISION_THRESHOLD, "down")

    if np.isfinite(min_distances_np).any():
        closest_idx = int(np.nanargmin(min_distances_np))
    else:
        closest_idx = None

    unsafe_exit_idx = None
    if closest_idx is not None:
        unsafe_exit_idx = first_crossing_after(min_distances_np, SAFE_DISTANCE, "up", closest_idx + 1)

    goal_reached_idx = None
    if goal_distance is not None:
        goal_reached_idx = first_crossing(goal_distance, GOAL_REACHED_RADIUS, "down")

    if unsafe_entry_idx is not None:
        events.append(EventMarker("unsafe_entry", "Unsafe approach begins", float(r_t_norm[unsafe_entry_idx]), "#d97706"))
    if collision_entry_idx is not None:
        events.append(EventMarker("collision_entry", "Collision zone entered", float(r_t_norm[collision_entry_idx]), "#dc2626"))
    if closest_idx is not None:
        events.append(EventMarker("closest_pass", "Closest approach", float(r_t_norm[closest_idx]), "#7c3aed", "-."))
    if unsafe_exit_idx is not None:
        events.append(EventMarker("unsafe_exit", "Unsafe approach ends", float(r_t_norm[unsafe_exit_idx]), "#059669"))
    if goal_reached_idx is not None:
        events.append(EventMarker("goal_reached", "Goal radius reached", float(r_t_norm[goal_reached_idx]), "#2563eb", ":"))

    write_events_summary(output_dir, events)

    colors = ["orange", "green", "red", "purple", "brown", "cyan", "magenta", "olive", "gray"]

    sphere_min_handles = []

    fig_traj, ax_traj = plt.subplots(figsize=(13.5, 8.8))
    ax_traj.plot(r_x_world, r_y_world, label="Robot Path", color="#2563eb", linewidth=2.5)
    ax_traj.scatter(r_x_world[0], r_y_world[0], color="#16a34a", s=52, zorder=4, label="Start")
    ax_traj.scatter(r_x_world[-1], r_y_world[-1], color="#dc2626", s=52, zorder=4, label="End")

    if goal_xy_world is not None:
        ax_traj.scatter(
            goal_xy_world[0],
            goal_xy_world[1],
            color="black",
            marker="*",
            s=110,
            zorder=5,
            label="Goal",
        )

    for sid in range(1, 10):
        sphere_x = np.array(spheres[sid]["x"], dtype=float)
        sphere_y = np.array(spheres[sid]["y"], dtype=float)
        if sphere_x.size and sphere_y.size:
            ax_traj.plot(
                sphere_x,
                sphere_y,
                linestyle="--",
                color=colors[(sid - 1) % len(colors)],
                alpha=0.7,
                linewidth=1.0,
                label=f"Sphere {sid}",
            )
        sphere_dist = np.array(distances_to_spheres[sid], dtype=float)
        if sphere_dist.size and np.isfinite(sphere_dist).any():
            min_value = float(np.nanmin(sphere_dist))
            sphere_min_handles.append(
                Line2D(
                    [0],
                    [0],
                    marker="o",
                    color="none",
                    markerfacecolor=colors[(sid - 1) % len(colors)],
                    markeredgecolor=colors[(sid - 1) % len(colors)],
                    markersize=6,
                    label=f"Sphere {sid}: {min_value:.2f} m",
                )
            )

    if closest_idx is not None and closest_idx < len(r_x_world) and closest_idx < len(r_y_world):
        closest_x = r_x_world[closest_idx]
        closest_y = r_y_world[closest_idx]
        closest_sphere_x = None
        closest_sphere_y = None
        closest_sphere_id = None
        if closest_idx < len(nearest_sphere_ids_np) and np.isfinite(nearest_sphere_ids_np[closest_idx]):
            closest_sphere_id = int(nearest_sphere_ids_np[closest_idx])
            if len(spheres[closest_sphere_id]["t"]) > 0:
                closest_time = r_t[closest_idx]
                closest_sphere_x = float(
                    np.interp(closest_time, spheres[closest_sphere_id]["t"], spheres[closest_sphere_id]["x"])
                )
                closest_sphere_y = float(
                    np.interp(closest_time, spheres[closest_sphere_id]["t"], spheres[closest_sphere_id]["y"])
                )

        ax_traj.scatter(
            [closest_x],
            [closest_y],
            s=48,
            color="#7f1d1d",
            zorder=6,
            label="Robot at d_min",
        )
        if closest_sphere_x is not None and closest_sphere_y is not None:
            ax_traj.scatter(
                [closest_sphere_x],
                [closest_sphere_y],
                s=34,
                color="#9a3412",
                zorder=6,
                label=f"Sphere {closest_sphere_id} at d_min",
            )
            ax_traj.plot(
                [closest_x, closest_sphere_x],
                [closest_y, closest_sphere_y],
                linestyle="--",
                color="#7f1d1d",
                linewidth=1.1,
                alpha=0.9,
                zorder=5,
            )
        ax_traj.annotate(
            f"d_min = {min_distances_np[closest_idx]:.2f} m",
            xy=(closest_x, closest_y),
            xytext=(8, 8),
            textcoords="offset points",
            color="#7f1d1d",
            fontsize=10,
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85),
        )

    ax_traj.set_title("Topological Path (2D Trajectories)", fontsize=14, fontweight="bold")
    ax_traj.set_xlabel("X [meters]", fontsize=12)
    ax_traj.set_ylabel("Y [meters]", fontsize=12)
    ax_traj.grid(True, linestyle=":", alpha=0.6)
    ax_traj.axis("equal")
    main_traj_legend = ax_traj.legend(
        loc="upper left",
        bbox_to_anchor=(1.02, 1.0),
        borderaxespad=0.0,
        fontsize=8.5,
    )
    ax_traj.add_artist(main_traj_legend)
    if sphere_min_handles:
        ax_traj.legend(
            handles=sphere_min_handles,
            title="Per-sphere minima",
            loc="upper left",
            bbox_to_anchor=(1.02, 0.42),
            borderaxespad=0.0,
            frameon=True,
            fontsize=8.0,
            title_fontsize=8.5,
        )
    fig_traj.tight_layout(rect=(0.0, 0.0, 0.76, 1.0))
    fig_traj.savefig(os.path.join(output_dir, "5_trajectory_context.png"), dpi=300, bbox_inches="tight")
    fig_traj.savefig(os.path.join(output_dir, "5_trajectory_context.pdf"), dpi=300, bbox_inches="tight")
    plt.close(fig_traj)

    subplot_count = 3 if goal_distance is not None else 2
    fig, axes = plt.subplots(subplot_count, 1, figsize=(12, 9 if subplot_count == 3 else 7.4), sharex=True)
    if subplot_count == 2:
        axes = np.array(axes)

    ax_safety = axes[0]
    for sid in range(1, 10):
        sphere_dist = np.array(distances_to_spheres[sid], dtype=float)
        if sphere_dist.size and np.isfinite(sphere_dist).any():
            ax_safety.plot(
                r_t_norm,
                sphere_dist,
                color=colors[(sid - 1) % len(colors)],
                alpha=0.22,
                linewidth=1.0,
            )

    for sid in range(1, 10):
        sphere_dist = np.array(distances_to_spheres[sid], dtype=float)
        if sphere_dist.size and np.isfinite(sphere_dist).any():
            min_idx = int(np.nanargmin(sphere_dist))
            min_value = float(sphere_dist[min_idx])
            ax_safety.scatter(
                [r_t_norm[min_idx]],
                [min_value],
                s=28,
                color=colors[(sid - 1) % len(colors)],
                edgecolors="white",
                linewidths=0.6,
                zorder=5,
            )

    ax_safety.plot(r_t_norm, min_distances_np, color="black", linewidth=2.4, label="Min distance")
    ax_safety.axhline(COLLISION_THRESHOLD, color="red", linestyle="--", linewidth=1.8, label="Collision threshold")
    ax_safety.axhline(SAFE_DISTANCE, color="green", linestyle=":", linewidth=1.8, label="Safe distance")
    ax_safety.fill_between(r_t_norm, 0, COLLISION_THRESHOLD, color="red", alpha=0.08)
    ax_safety.set_ylabel("Distance [m]")
    ax_safety.set_title("Safety and event timeline", fontsize=13, fontweight="bold")
    ax_safety.grid(True, linestyle=":", alpha=0.6)

    ax_kin = axes[1]
    ax_kin.plot(r_t_norm, r_v, color="#2563eb", linewidth=2.0, label="Linear velocity")
    ax_kin.set_ylabel("Linear v [m/s]", color="#2563eb")
    ax_kin.tick_params(axis="y", labelcolor="#2563eb")
    ax_kin.grid(True, linestyle=":", alpha=0.6)
    ax_kin_b = ax_kin.twinx()
    ax_kin_b.plot(r_t_norm, r_w, color="#ea580c", linewidth=1.6, alpha=0.9, label="Angular velocity")
    ax_kin_b.set_ylabel("Angular w [rad/s]", color="#ea580c")
    ax_kin_b.tick_params(axis="y", labelcolor="#ea580c")

    legend_lines_kin, legend_labels_kin = ax_kin.get_legend_handles_labels()
    legend_lines_kin_b, legend_labels_kin_b = ax_kin_b.get_legend_handles_labels()
    ax_kin.legend(
        legend_lines_kin + legend_lines_kin_b,
        legend_labels_kin + legend_labels_kin_b,
        loc="upper left",
        bbox_to_anchor=(1.02, 1.0),
        borderaxespad=0.0,
    )

    plot_axes = [ax_safety, ax_kin]
    if goal_distance is not None:
        ax_goal = axes[2]
        ax_goal.plot(r_t_norm, goal_distance, color="#7c3aed", linewidth=2.0, label="Distance to goal")
        ax_goal.axhline(GOAL_REACHED_RADIUS, color="#2563eb", linestyle=":", linewidth=1.5, label="Goal radius")
        ax_goal.set_ylabel("Goal dist [m]")
        ax_goal.set_xlabel("Time [s]")
        ax_goal.grid(True, linestyle=":", alpha=0.6)
        ax_goal.legend(
            loc="upper left",
            bbox_to_anchor=(1.02, 1.0),
            borderaxespad=0.0,
        )
        plot_axes.append(ax_goal)
    else:
        ax_kin.set_xlabel("Time [s]")

    add_event_lines(plot_axes, events)

    safety_lines, safety_labels = ax_safety.get_legend_handles_labels()
    main_safety_legend = ax_safety.legend(
        safety_lines,
        safety_labels,
        loc="upper left",
        bbox_to_anchor=(1.02, 1.0),
        borderaxespad=0.0,
        frameon=True,
    )
    ax_safety.add_artist(main_safety_legend)

    fig.tight_layout(rect=(0.0, 0.0, 0.7, 1.0))
    fig.savefig(os.path.join(output_dir, "6_composite_timeline.png"), dpi=300, bbox_inches="tight")
    fig.savefig(os.path.join(output_dir, "6_composite_timeline.pdf"), dpi=300, bbox_inches="tight")
    plt.close(fig)

    print(f"Wrote composite timeline plots to: {output_dir}")


if __name__ == "__main__":
    main()
