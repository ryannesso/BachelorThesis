#!/usr/bin/env python3
import argparse
import csv
import os
import select
import signal
import subprocess
import sys
import time
from typing import Optional, Tuple


DEFAULT_BAG_TOPICS = [
    "/odometry/filtered",
    "/tf",
    "/tf_static",
    "/map",
    "/move_base/global_costmap/costmap",
    "/move_base/current_goal",
    "/move_base_simple/goal",
]
DEFAULT_REGEX = "/moving_sphere_.*/odom"

_active_roslaunch: Optional[subprocess.Popen] = None
_active_rosbag: Optional[subprocess.Popen] = None


def _start_process(cmd: list) -> subprocess.Popen:
    return subprocess.Popen(
        cmd,
        preexec_fn=os.setsid,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
    )


def _stop_process(proc: Optional[subprocess.Popen], name: str, timeout_s: float = 8.0) -> None:
    if proc is None:
        return
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=timeout_s)
        except Exception:
            pass
    except Exception:
        pass


def _handle_signal(signum, frame) -> None:
    _stop_process(_active_rosbag, "rosbag")
    _stop_process(_active_roslaunch, "roslaunch")
    raise SystemExit(1)


def _wait_for_move_base_result(timeout_s: float) -> Tuple[bool, float]:
    cmd = ["rostopic", "echo", "-n", "1", "/move_base/result"]
    start = time.time()
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        proc.wait(timeout=timeout_s)
        return True, time.time() - start
    except subprocess.TimeoutExpired:
        return False, time.time() - start


def _read_odom_xy() -> Optional[Tuple[float, float]]:
    cmd = ["rostopic", "echo", "-n", "1", "-p", "/odometry/filtered"]
    try:
        output = subprocess.check_output(cmd, stderr=subprocess.DEVNULL, text=True)
    except Exception:
        return None

    lines = [line.strip() for line in output.splitlines() if line.strip()]
    if len(lines) < 2:
        return None

    header = lines[0].split(",")
    values = lines[-1].split(",")
    if len(header) != len(values):
        return None

    try:
        x_idx = header.index("pose.pose.position.x")
        y_idx = header.index("pose.pose.position.y")
        x = float(values[x_idx])
        y = float(values[y_idx])
        return x, y
    except Exception:
        return None


def _wait_for_goal_radius(
    goal_x: float,
    goal_y: float,
    radius: float,
    timeout_s: float,
    manual_stop_path: str,
) -> Tuple[str, float]:
    start = time.time()
    while True:
        elapsed = time.time() - start
        if elapsed >= timeout_s:
            return "timeout", elapsed

        if sys.stdin and sys.stdin.isatty():
            ready, _, _ = select.select([sys.stdin], [], [], 0.0)
            if ready:
                _ = sys.stdin.readline()
                return "manual_stop", elapsed

        if os.path.isfile(manual_stop_path):
            try:
                os.remove(manual_stop_path)
            except Exception:
                pass
            return "manual_stop", elapsed

        pos = _read_odom_xy()
        if pos is not None:
            dx = pos[0] - goal_x
            dy = pos[1] - goal_y
            if (dx * dx + dy * dy) <= (radius * radius):
                return "goal_radius", elapsed

        time.sleep(0.5)


def run_batch(args: argparse.Namespace) -> None:
    global _active_roslaunch, _active_rosbag
    output_dir = os.path.abspath(args.output_dir)
    os.makedirs(output_dir, exist_ok=True)

    bag_dir = os.path.join(output_dir, "bags")
    os.makedirs(bag_dir, exist_ok=True)

    seeds_path = os.path.join(output_dir, "seeds.txt")
    results_path = os.path.join(output_dir, "run_results.csv")
    manual_stop_path = os.path.join(output_dir, args.manual_stop_file)

    with open(seeds_path, "w", encoding="utf-8") as f:
        f.write("run_index,seed\n")

    with open(results_path, "w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["run_index", "seed", "bag", "result", "elapsed_s"])

    try:
        for i in range(1, args.runs + 1):
            seed = args.seed_start + (i - 1)
            bag_name = f"{args.bag_prefix}{i}.bag"
            bag_path = os.path.join(bag_dir, bag_name)

            with open(seeds_path, "a", encoding="utf-8") as f:
                f.write(f"{i},{seed}\n")

            launch_cmd = [
                "roslaunch",
                "mrvk_gazebo",
                "robot.launch",
                f"seed:={seed}",
                f"goal_x:={args.goal_x}",
                f"goal_y:={args.goal_y}",
            ]

            _active_roslaunch = _start_process(launch_cmd)
            time.sleep(args.startup_wait)

            rosbag_cmd = [
                "rosbag",
                "record",
                "-O",
                bag_path,
            ] + DEFAULT_BAG_TOPICS + ["-e", DEFAULT_REGEX]

            _active_rosbag = _start_process(rosbag_cmd)

            if args.goal_x is not None and args.goal_y is not None:
                result, elapsed = _wait_for_goal_radius(
                    args.goal_x,
                    args.goal_y,
                    args.goal_radius,
                    args.timeout_s,
                    manual_stop_path,
                )
            else:
                reached, elapsed = _wait_for_move_base_result(args.timeout_s)
                result = "goal_or_result" if reached else "timeout"

            _stop_process(_active_rosbag, "rosbag")
            _active_rosbag = None
            _stop_process(_active_roslaunch, "roslaunch")
            _active_roslaunch = None

            with open(results_path, "a", encoding="utf-8", newline="") as f:
                writer = csv.writer(f)
                writer.writerow([i, seed, bag_name, result, f"{elapsed:.2f}"])

            time.sleep(args.restart_wait)
    finally:
        _stop_process(_active_rosbag, "rosbag")
        _stop_process(_active_roslaunch, "roslaunch")
        _active_rosbag = None
        _active_roslaunch = None

    gp_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gp.py")
    for i in range(1, args.runs + 1):
        bag_name = f"{args.bag_prefix}{i}.bag"
        bag_path = os.path.join(bag_dir, bag_name)
        if not os.path.isfile(bag_path):
            print(f"Missing bag, skipping: {bag_path}")
            continue
        subprocess.run(
            [
                "python3",
                gp_path,
                "--bag",
                bag_path,
                "--output-root",
                output_dir,
            ],
            check=False,
        )

    print(f"Done. Results in: {output_dir}")


def main() -> None:
    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    default_out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bp_ok/9_sph", "4_pokus_dwa")

    parser = argparse.ArgumentParser(description="Batch runs for 9-sphere simulation")
    parser.add_argument("--runs", type=int, default=30, help="Number of runs")
    parser.add_argument("--seed-start", type=int, default=1, help="Starting seed")
    parser.add_argument("--timeout-s", type=float, default=45.0, help="Max time per run")
    parser.add_argument("--startup-wait", type=float, default=0.1, help="Wait before recording")
    parser.add_argument("--restart-wait", type=float, default=3.0, help="Wait between runs")
    parser.add_argument("--bag-prefix", default="dwa9_", help="Bag prefix name")
    parser.add_argument("--output-dir", default=default_out, help="Output directory")
    parser.add_argument("--goal-x", type=float, default=11.421, help="Goal X (odom/map frame)")
    parser.add_argument("--goal-y", type=float, default=0.955, help="Goal Y (odom/map frame)")
    parser.add_argument("--goal-radius", type=float, default=1.0, help="Goal radius in meters")
    parser.add_argument(
        "--manual-stop-file",
        default="stop_current",
        help="Filename to stop current run when created inside output dir",
    )

    args = parser.parse_args()
    run_batch(args)


if __name__ == "__main__":
    main()
