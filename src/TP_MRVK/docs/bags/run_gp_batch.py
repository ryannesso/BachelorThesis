#!/usr/bin/env python3
import argparse
import glob
import os
import subprocess


def main() -> None:
    parser = argparse.ArgumentParser(description="Run gp.py for bags in a directory")
    parser.add_argument(
        "--bags-dir",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "bp_ok", "9_sph", "1_pokus_dwa", "bags"),
        help="Directory with bag files",
    )
    parser.add_argument(
        "--output-root",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "bp_ok", "9_sph", "1_pokus_dwa"),
        help="Root output directory for results",
    )
    parser.add_argument("--pattern", default="imp9_*.bag", help="Bag filename pattern")
    parser.add_argument("--limit", type=int, default=10, help="Max number of bags to process")
    args = parser.parse_args()

    bags_dir = os.path.abspath(args.bags_dir)
    output_root = os.path.abspath(args.output_root)
    gp_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gp.py")

    if not os.path.isdir(bags_dir):
        print(f"Bags directory not found: {bags_dir}")
        return

    pattern_path = os.path.join(bags_dir, args.pattern)
    bag_files = sorted(os.path.basename(p) for p in glob.glob(pattern_path))

    bag_files = bag_files[: args.limit]
    if not bag_files:
        print("No bag files found.")
        return

    os.makedirs(output_root, exist_ok=True)

    for bag_name in bag_files:
        bag_path = os.path.join(bags_dir, bag_name)
        subprocess.run(
            [
                "python3",
                gp_path,
                "--bag",
                bag_path,
                "--output-root",
                output_root,
            ],
            check=False,
        )

    print(f"Done. Results in: {output_root}")


if __name__ == "__main__":
    main()
